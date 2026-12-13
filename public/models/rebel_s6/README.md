# 3D-модель COMAU REBEL S6-0.75

## Что есть

5 STL-файлов от пользователя (бинарь STL, единицы = **миллиметры**):

| Файл | Звено | Треугольников | Размеры (мм) X×Y×Z | Статус |
|---|---|---|---|---|
| `meshes/base.stl` | База (колонна) | 18 587 | 312×174×732 | OK |
| `meshes/link1.stl` | Первое плечо | 10 782 | 595×135×577 | OK |
| `meshes/link2.stl` | Второе плечо | 39 850 | 404×145×360 | OK |
| `meshes/link3.stl` | Z-слайдер | **0** | — | **ПУСТОЙ** (84 байта, заголовок только) |
| `meshes/link4.stl` | Шпиндель/wrist | 2 952 | 39×39×410 | OK |

## Структура робота (4-осевой SCARA)

```
base_link (fixed, Z=0..732 мм)
  └── joint1 (revolute Z, pivot@0,0,700) → link1 (плечо 1, 595 мм)
        └── joint2 (revolute Z, pivot@471,0,700) → link2 (плечо 2, 405 мм)
              └── joint3 (prismatic Z, pivot@750.007,0,400) → link3 (Z-слайдер, ход 200 мм)
                    └── joint4 (revolute Z, pivot@750.007,0,211) → link4 (шпиндель, 410 мм)
```

Досягаемость по X ≈ 770 мм — совпадает с моделью S6-**0.75** (750 мм номинал).

## Что пустой link3

Файл `link3.stl` повреждён при передаче (84 байта вместо реального мэша).
В manifest и URDF он заменён на **цилиндр-примитив** (30 мм × 180 мм) как placeholder.
Когда получишь реальный mesh — замени в `manifest.json`:
```json
"meshFile": "__primitive_cylinder__"  →  "meshFile": "meshes/link3.stl"
```
И в `rebel_s6.urdf` — раскомментируй `<mesh>` и удали `<cylinder>`.

## Файлы

```
public/models/rebel_s6/
├── README.md                ← этот файл
├── manifest.json            ← конфиг для StlRobotLoader (TS-класс)
├── rebel_s6.urdf            ← URDF (приближённый) для urdf-loader / RViz
├── mesh_metadata.json       ← bbox/centroid каждого STL (для отладки)
└── meshes/
    ├── base.stl             ← 908 KB
    ├── link1.stl            ← 527 KB
    ├── link2.stl            ← 2.0 MB
    ├── link3.stl            ← 84 B (ПУСТОЙ, placeholder)
    └── link4.stl            ← 145 KB
```

## Два способа загрузки

### Способ 1: StlRobotLoader (рекомендуется)

Прямой загрузчик STL без URDF. Кладёт каждый mesh в мировую СК как в CAD-файле,
оборачивает звено в THREE.Group с pivot-точкой в оси вращения joint.

```typescript
import { StlRobotLoader } from '@/three/StlRobotLoader';

const loader = new StlRobotLoader();
const robot = await loader.load();  // использует встроенный manifest
loader.attachTo(scene);

// двигать звенья:
loader.setJointAngleDeg(1, 45);   // joint1 = 45°
loader.setJointAngleDeg(2, -30);  // joint2 = -30°
loader.setJointPositionsDeg([45, -30, 0, 0]);  // все 4

// TCP-позиция:
const tcp = loader.getTcpPosition();
```

Плюсы: не требует точных D-H параметров, работает сразу.
Минусы: pivot-точки приближённые (из bbox центроидов).

### Способ 2: RobotModel.ts + URDF

Через `urdf-loader` npm. Использует `rebel_s6.urdf`.

```typescript
import { RobotModel } from '@/three/RobotModel';

const model = new RobotModel(scene);
await model.loadUrdf('/models/rebel_s6/rebel_s6.urdf');
model.setJointPositions([45, -30, 0, 0]);  // deg
```

Плюсы: стандартный ROS-формат, работает с `robot_state_publisher`.
Минусы: требует точных D-H параметров (сейчас приближения).

## Как уточнить pivot-точки / D-H параметры

Сейчас в `manifest.json` и `rebel_s6.urdf` используются приближения:

| Joint | pivotWorld (м) | Источник |
|---|---|---|
| joint1 | (0, 0, 0.700) | верх базы (Z_max базы = 732 мм) |
| joint2 | (0.471, 0, 0.700) | активная calibration correction +10 мм от исходных 0.461 |
| joint3 | (0.7500072, 0, 0.400) | bbox centre link4 STL, nominal frame после Z -120 мм |
| joint4 | (0.7500072, 0, 0.211) | bbox centre spindle/link4 STL после Z -120 мм |

Чтобы получить **точные** значения:
1. Запросить D-H таблицу у COMAU (через дистрибьютора).
2. ИЛИ открыть CAD-сборку в SolidWorks/Fusion360 и снять координаты origin каждого звена.
3. ИЛИ идентифицировать экспериментально: вращать joint на 90°, измерить координату TCP, решить систему.

После получения точных значений — обновить `manifest.json` и `rebel_s6.urdf` (поля `pivotWorld`, `meshOffsetFromPivot`, `origin xyz`).

## Тестирование визуализации

1. Скопируй `public/models/` в свой Next.js проект.
2. Создай компонент:
```tsx
'use client';
import { useEffect, useRef } from 'react';
import * as THREE from 'three';
import { StlRobotLoader } from '@/three/StlRobotLoader';

export function Robot3DView() {
  const mountRef = useRef<HTMLDivElement>(null);
  useEffect(() => {
    const scene = new THREE.Scene();
    const camera = new THREE.PerspectiveCamera(50, 1, 0.1, 100);
    camera.position.set(1.5, 1.5, 1.2);
    camera.lookAt(0.4, 0, 0.3);
    const renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setSize(800, 600);
    mountRef.current?.appendChild(renderer.domElement);

    scene.add(new THREE.AmbientLight(0xffffff, 0.5));
    const dir = new THREE.DirectionalLight(0xffffff, 1);
    dir.position.set(2, 3, 2);
    scene.add(dir);

    const loader = new StlRobotLoader();
    loader.load().then(() => {
      loader.attachTo(scene);
      loader.setJointPositionsDeg([0, 0, 0, 0]);
      renderer.render(scene, camera);
    });
  }, []);
  return <div ref={mountRef} />;
}
```

3. Запусти `npm run dev`, открой страницу. Робот должен появиться в собранной позе.

## Интеграция с ROS2

После загрузки модели — подписаться на `/joint_states` и обновлять углы:

```typescript
import { getRosClient } from '@/ros2/RosClient';

const ros = getRosClient();
ros.subscribe('/joint_states', 'sensor_msgs/JointState', (msg) => {
  // msg.position = [joint1_rad, joint2_rad, joint3_m, joint4_rad]
  loader.setJointAngleRad(1, msg.position[0]);
  loader.setJointAngleRad(2, msg.position[1]);
  // joint3 prismatic — значение в метрах
  loader.setJointAngleRad(3, msg.position[2]);
  loader.setJointAngleRad(4, msg.position[3]);
  renderer.render(scene, camera);
});
```

## Известные ограничения

1. **link3.stl пустой** — placeholder-цилиндр. Заменить при получении реального mesh.
2. **Pivot-точки приближённые** — визуализация может немного "съезжать" при вращении звеньев. Уточнить по CAD.
3. **TCP-позиция** упрощённая (без полного FK). Для SafeZone-валидации нужен точный FK — реализовать в `SafeZoneValidator.ts` через D-H параметры.
4. **Без коллизий** — STL только visual. Для физики (Rapier) нужно создать collision-геометрию (упрощённую: цилиндры/боксы вместо полных mesh).
