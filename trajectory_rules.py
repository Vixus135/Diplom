"""Planar TCP checks in millimetres. Simulation only."""
import math

DEFAULT_POLYGON = '-300 -500; 800 -500; 800 500; -300 500'
HELP = {
    'max_speed': 'Максимальная скорость задаёт верхний предел V в процентах для точки или команды PDL до применения GenOVR. Превышение блокирует старт.',
    'zone': 'Запретный круг. Задайте X Y R в мм. Касание границы и проход через круг запрещены, даже если обе точки снаружи.',
    'safe_zone': 'Разрешённый круг X Y R в мм. Весь путь центра инструмента должен остаться внутри или на границе.',
    'safe_zone_poly': 'Допустимая область XY в мм. Перечислите вершины по контуру через точку с запятой. Контур замыкается автоматически. Все включённые ограничения действуют одновременно.',
    'singularity': 'Сингулярность возникает при выпрямлении плеча и предплечья. Правило исключает |J2| менее 5°, включая начальную позу. Сначала отведите J2 вручную.',
    'joint_limits': 'Углы J1, J2, J4 в градусах и ход J3 в мм всегда проверяются по пределам модели.',
    'blend': 'Радиус сглаживания задаёт допустимое скругление угла в мм. Правило ограничивает поле Blend. Симулятор останавливается в точках и не строит дугу скругления.'
}


def cross(a,b,c):
    return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])


def distance(p,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]
    t=((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy or 1)
    t=min(1,max(0,t))
    return math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)


def inside(p,edges):
    odd=False
    for a,b in edges:
        if distance(p,a,b)<1e-7:
            return True
        if (a[1]>p[1]) != (b[1]>p[1]) and cross(a,b,p)/(b[1]-a[1])>0:
            odd=not odd
    return odd


def intersections(a,b,c,d):
    x,y=cross(c,d,a),cross(c,d,b)
    if x!=y and x*y<=0 and cross(a,b,c)*cross(a,b,d)<=0:
        yield x/(x-y)


def contained(a,b,edges):
    if not inside(a,edges) or not inside(b,edges):
        return False
    # Test every interval between crossings, including for concave polygons.
    cuts=sorted([0,1]+[t for c,d in edges for t in intersections(a,b,c,d)])
    for lo,hi in zip(cuts,cuts[1:]):
        if not inside(tuple(x+(y-x)*(lo+hi)/2 for x,y in zip(a,b)),edges):
            return False
    return True


def parse_rules(rules):
    result=[]
    for rule in rules:
        if not rule.get('enabled'):
            continue
        kind=rule['type']
        raw=str(rule.get('value',''))
        try:
            if kind=='safe_zone_poly':
                points=[tuple(map(float,s.split())) for s in raw.split(';') if s.strip()]
                if points and points[0]==points[-1]:
                    points.pop()
                if len(set(points))!=len(points) or len(points)<3 or any(
                        len(p)!=2 or not all(map(math.isfinite,p)) for p in points):
                    raise ValueError
                arg=list(zip(points,points[1:]+points[:1]))
                if abs(sum(cross((0,0),a,b) for a,b in arg))<1e-7:
                    raise ValueError
                for i,(a,b) in enumerate(arg):
                    for c,d in arg[i+1:]:
                        if not {a,b}.intersection((c,d)) and (list(intersections(a,b,c,d))
                                or min(distance(c,a,b),distance(d,a,b),distance(a,c,d),distance(b,c,d))<1e-8):
                            raise ValueError
            elif kind in ('safe_zone','zone'):
                x,y,r=map(float,raw.split())
                if not all(map(math.isfinite,(x,y,r))) or r<=0:
                    raise ValueError
                arg=((x,y),r)
            elif kind in ('max_speed','blend'):
                arg=float(raw)
                if not math.isfinite(arg) or arg<0 or (kind=='max_speed' and not 0<arg<=100):
                    raise ValueError
            elif kind in ('joint_limits','singularity'):
                arg=None
            else:
                raise ValueError
        except ValueError:
            raise ValueError(f'SIM-120 · Ошибка правила {kind}: {raw}') from None
        result.append((kind,arg))
    return result


def check_segment(rules,a,b,j2,speed,blend,label):
    for kind,arg in rules:
        error=None
        if kind=='max_speed' and speed>arg:
            error=f'V={speed:g}% выше {arg:g}%'
        elif kind=='blend' and not 0<=blend<=arg:
            error=f'Blend вне 0…{arg:g} мм'
        elif kind=='singularity' and abs(j2)<5:
            error='сингулярность J2'
        elif kind=='zone' and distance(arg[0],a,b)<=arg[1]:
            error='пересечение запретного круга'
        elif kind=='safe_zone' and max(math.dist(a,arg[0]),math.dist(b,arg[0]))>arg[1]+1e-7:
            error='выход из допустимого круга'
        elif kind=='safe_zone_poly' and not contained(a,b,arg):
            error='выход из безопасного многоугольника'
        if error:
            raise ValueError(f'SIM-121 · {label}: {error} около X={b[0]:.1f} Y={b[1]:.1f} мм')
