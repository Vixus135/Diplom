"""Functional elevation of the Rebel cell. All coordinates are diagram units."""
import math
from PyQt5.QtCore import Qt, QPointF, QRectF
from PyQt5.QtGui import QColor, QLinearGradient, QPen, QPolygonF
from control_runtime import OperatingMode


def draw_cell(view, p, robot, axes):
    dark = view.app.dark_mode
    sim = view.app._runtime_mode is OperatingMode.SIMULATION
    valid = sim or view.app._fresh
    run = sim and view.app.drive.isChecked() and robot.r1c4_estop
    grip = run and robot.r1c4_io.get('GRIPPER_CLOSED', False)
    bg, grid, ink, muted, panel, rim, power, signal, air, warning = map(QColor, (
        ('#131c26','#243342','#eff6ff','#b3c5d5','#202e3d','#4c647a',
         '#71b9ff','#48dfbc','#d5a1ff','#ffbf57') if dark else
        ('#eef3f6','#dce5eb','#172b3b','#475d71','#ffffff','#92a6b6',
         '#065ca9','#00745d','#813aad','#a34600')))
    metal = QColor('#8ba0b4')
    black = QColor('#152331')
    steel = QColor('#c3d1db')
    orange = QColor('#ff902a')
    live = signal if valid else muted
    scale = min(view.width()/1200, view.height()/590)
    p.fillRect(view.rect(), bg)
    p.translate((view.width()-1200*scale)/2, (view.height()-590*scale)/2)
    p.scale(scale, scale)
    transform = p.worldTransform()

    def wire(points, color, size=2, dashed=False):
        p.setPen(QPen(color, size, Qt.DashLine if dashed else Qt.SolidLine,
                      Qt.RoundCap, Qt.RoundJoin))
        p.setBrush(Qt.NoBrush)
        p.drawPolyline(QPolygonF([QPointF(*pt) for pt in points]))

    def block(x,y,w,h,fill,edge=None,r=4):
        p.setPen(QPen(edge,1.3) if edge else Qt.NoPen)
        p.setBrush(fill)
        p.drawRoundedRect(QRectF(x,y,w,h),r,r)

    def disc(x,y,r,fill,edge=None):
        p.setPen(QPen(edge,1.6) if edge else Qt.NoPen)
        p.setBrush(fill)
        p.drawEllipse(QPointF(x,y),r,r)

    def txt(x,y,text,size=15,color=ink,bold=False,align=Qt.AlignHCenter):
        f=p.font()
        f.setPixelSize(size)
        f.setBold(bold)
        p.setFont(f)
        p.setPen(color)
        p.drawText(QRectF(x-(0 if align==Qt.AlignLeft else 160),y-15,320,30),
                   align|Qt.AlignVCenter,text)

    def arrow(x,y,angle,color):
        p.save()
        p.translate(x,y)
        p.rotate(angle)
        p.setPen(Qt.NoPen)
        p.setBrush(color)
        p.drawPolygon(QPolygonF([QPointF(0,0),QPointF(-10,-5),QPointF(-10,5)]))
        p.restore()

    def bevel(x,y,w,h,color,r=5,vertical=False):
        g=QLinearGradient(x,y,x+w if vertical else x,y if vertical else y+h)
        for t,c in ((0,color.darker(125)),(.22,color.lighter(124)),
                    (.48,color),(1,color.darker(147))):
            g.setColorAt(t,c)
        block(x,y,w,h,g,black,r)

    p.setPen(QPen(grid,1.7))
    for x in range(10,1200,20):
        for y in range(50,585,20):
            p.drawPoint(x,y)
    for x,c,title,dash in ((20,power,'Питание',False),(181,signal,'Энкодеры',True),
                           (356,air,'Воздух',False),(495,muted,'Механика',True)):
        wire([(x,24),(x+34,24)],c,2,dash)
        txt(x+45,24,title,15,ink,False,Qt.AlignLeft)
    txt(992,24,'Выберите узел для просмотра оси  →',15,muted)
    wire([(15,45),(1185,45)],rim,1)

    # Common cable sets: the taps represent individual conductors, not a fieldbus.
    block(18,65,219,394,panel,rim,9)
    txt(128,91,'R1C-4',23,ink,True)
    block(33,115,187,68,bg,rim)
    txt(126,135,'OPS 1050',16,ink,True)
    txt(126,162,('E-STOP' if not robot.r1c4_estop else
        'DRIVE ON' if run else 'DRIVE OFF') if sim else
        'ROS 2 · приём' if valid else 'Нет данных',16,
        signal if run or (not sim and valid) else warning,True)
    wire([(126,183),(126,214)],power)
    block(35,192,181,15,panel)
    txt(126,198,'24 В DC   →   X100',14,power,True)
    block(33,215,187,104,bg,rim)
    txt(126,235,'ACOPOS P3',17,ink,True)
    view.drive_hits=[]
    for i in range(4):
        x=45+i*42
        view.drive_hits.append(transform.mapRect(QRectF(x,254,36,53)))
        bevel(x,254,36,53,metal,3,True)
        block(x+4,260,28,21,black)
        txt(x+18,270,'J'+str(i+1),13,steel,True)
        for yy in (287,292,297):
            wire([(x+7,yy),(x+29,yy)],black,1)
    wire([(58,319),(58,339),(77,339)],power)
    block(77,330,25,18,bg,power,2)
    block(102,335,4,8,power)
    txt(89,339,'+ −',11,power,True)
    txt(162,339,'X102  Резерв',13,muted,True)
    txt(128,361,'Шина модели',14,muted)
    txt(128,381,f'{robot.bus_voltage:.1f} В' if sim else '—',18,ink,True)
    wire([(36,396),(218,396)],rim,1)
    txt(128,412,'Мощность',14,muted)
    txt(128,438,view.app.energy_monitor_labels['power'].text() if sim else '—',19,ink,True)
    wire([(220,285),(276,285),(276,108),(1011,108)],power,2.4)
    wire([(1091,71),(253,71),(253,249),(220,249)],live,2,True)
    arrow(220,249,180,live)
    arrow(276,155,-90,power)
    for y,t,c in ((71,'X1 → X10',live),(108,'X60 → X2',power)):
        block(284,y-12,94,24,bg)
        txt(331,y,t,15,c,True)

    # Fixed side view keeps the four callouts legible throughout a cycle.
    # The spindle moves with J3, and the index marks rotate with the other axes.
    z=robot.joints[2]['angle'] if valid else 0
    tip=420-z*.22
    bevel(320,442,168,18,metal)
    bevel(348,331,111,113,steel,8,True)
    bevel(341,320,125,23,metal)
    bevel(349,303,438,32,orange,13)
    bevel(690,277,396,47,orange,16)
    bevel(717,265,321,15,metal)
    bevel(998,tip-150,24,150,steel,3,True)
    for y in range(int(tip-145),int(tip-15),8):
        wire([(1000,y),(1019,y-4)],black,1)
    bevel(968,276,84,54,orange,9)
    bevel(983,328,54,15,metal)
    bevel(980,tip-9,60,17,metal)
    bevel(990,tip+7,40,13,steel)
    txt(560,319,'COMAU   REBEL  S6',16,black,True)
    for i,x,y in ((0,402,317),(1,717,298),(3,1010,tip)):
        radius=27 if i!=3 else 17
        disc(x,y,radius,metal,black)
        disc(x,y,radius-5,black,steel)
        if valid:
            a=math.radians(robot.joints[i]['angle']-90)
            disc(x+(radius-3)*math.cos(a),y+(radius-3)*math.sin(a),4,orange)
        txt(x,y,'J'+str(i+1),13,steel,True)
    txt(1010,301,'J3',16,black,True)
    wire([(1071,344),(1071,383)],muted)
    arrow(1071,344,-90,muted)
    arrow(1071,383,90,muted)
    txt(1110,364,'Z',18,muted,True)
    txt(404,391,'S6',24,black,True)
    for x in (332,476):
        disc(x,451,4,black)
    txt(724,400,'TCP   /   мм',14,muted,True)
    txt(724,427,'     '.join(f'{k}  {robot.tcp[k.lower()]:.1f}' for k in ('X','Y','Z'))
        if valid else 'Нет данных',18,ink,True)

    view.rows=[]
    view.joint_hits=[]
    for i,x in enumerate((402,605,808,1011)):
        j,axis=robot.joints[i],robot.r1c4_axes[i]
        n=str(i+1)
        unit='мм' if i==2 else '°'
        alarm=sim and (j['load']>=88 or j['temp']>40 or view.app._delay_count[i]>=25)
        rect=QRectF(x-19,123,185,118)
        view.rows.append(transform.mapRect(rect))
        if alarm or view.hover==i or (view.hasFocus() and view.selected==i):
            block(rect.x(),rect.y(),rect.width(),rect.height(),panel,warning if alarm else power,8)
        wire([(x,108),(x,156)],power,2.4)
        arrow(x,156,90,power)
        disc(x,108,4,power)
        # Bridge the power conductor without a junction.
        block(x+74,102,12,12,bg)
        wire([(x+80,160),(x+80,153),(x+145,153),(x+145,117),(x+80,117),(x+80,71)],live,2,True)
        arrow(x+80,80,-90,live)
        disc(x+80,71,4,live)
        txt(x+73,139,'J'+n+'   '+axes[i][0],16,warning if alarm else ink,True)
        bevel(x-12,158,66,34,metal,5)
        bevel(x+50,169,17,12,steel,2)
        block(x+60,159,40,32,panel,live,5)
        txt(x+80,175,'E'+n,15,live,True)
        txt(x+20,175,'M'+n,16,black,True)
        txt(x+132,176,axes[i][1],13,muted,True)
        txt(x+71,208,f"{j['angle']:+.1f} {unit}" if valid else '—',18,ink,True)
        txt(x+71,230,f"{axis['curr']:.2f} А   {j['temp']:.1f} °C" if sim else
            f"{axis['speed']:.1f} {unit}/с" if valid and axis.get('has_velocity') else '—',15,muted)
        route=[[(402,244),(402,289)],[(605,244),(605,257),(717,257),(717,270)],
               [(808,244),(808,253),(953,253),(953,265)],
               [(1105,244),(1157,244),(1157,tip),(1040,tip)]][i]
        wire(route,muted,1.7,True)
        disc(*route[0],3,muted)
        joint=[(402,317),(717,298),(1010,301),(1010,tip)][i]
        view.joint_hits.append(transform.mapRect(QRectF(joint[0]-27,joint[1]-24,54,48)))

    # Pneumatic training circuit, separate from electrical feedback.
    wire([(15,478),(1185,478)],rim,1)
    c=air if sim else muted
    txt(103,508,'AIR-1',17,c,True)
    txt(103,559,'6,0 бар' if sim else '—',16,ink,True)
    wire([(32,533),(191,533)],c,3)
    disc(191,533,4,c)
    arrow(175,533,0,c)
    # Separate functional branches for the gripper and vacuum.
    for y,tag,value,end in (
            (508,'Y3   /   Захват',('Закрыт' if grip else 'Открыт' if run else 'Откл.')
             + ('    ·    AIR-2   5,5 бар' if grip else '    ·    AIR-2   0 бар'),998),
            (558,'Y1   /   Вакуум',f'−{robot.vacuum*10:.1f} кПа' if grip else '0 кПа',1022)):
        wire([(191,533),(191,y),(end,y),(end,tip+20)],c,2.4)
        arrow(903,y,0,c)
        block(265,y-13,46,26,c if grip else bg,c,2)
        wire([(267,y-12),(309,y+12),(309,y-12),(267,y+12),(267,y-12)],
             black if grip else c,2)
        block(343,y-14,161,28,bg)
        txt(423,y,tag,16,ink,True)
        block(575,y-14,262,28,bg)
        txt(706,y,value if sim else 'Нет канала',16,c,True)
    txt(1101,518,'Пневматика',15,muted,True)
    txt(1101,544,'Сценарий' if sim else 'Нет I/O',15,muted)
