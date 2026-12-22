import os
import time
from pathlib import Path
import math
import pytest

os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from control_runtime import JointStateSnapshot
from trajectory_rules import parse_rules, contained, check_segment
import pril


@pytest.fixture
def window(tmp_path,monkeypatch):
    app=pril.QApplication.instance() or pril.QApplication([])
    monkeypatch.setattr(pril.QStandardPaths,'writableLocation',lambda *_:str(tmp_path))
    w=pril.RobotTwinApp()
    w.sim_timer.stop()
    w.clock_timer.stop()
    monkeypatch.setattr(w.ros_state_worker,'start',lambda:None)
    yield w
    w.close()
    app.processEvents()


def test_concave_crossing_and_circle():
    poly=parse_rules([dict(type='safe_zone_poly',enabled=True,
        value='0 0; 10 0; 10 10; 6 10; 6 5; 4 5; 4 10; 0 10')])[0][1]
    assert contained((0,0),(10,0),poly)
    assert not contained((2,8),(8,8),poly)
    with pytest.raises(ValueError,match='SIM-121'):
        check_segment([('zone',((0,0),.1))],(-1,0),(1,0),45,50,0,'W2')
    with pytest.raises(ValueError,match='SIM-120'):
        parse_rules([dict(type='safe_zone_poly',enabled=True,value='0 0;1 1;0 1;1 0')])


def test_load_run_and_log(window,monkeypatch):
    w=window
    r=w.get_current_robot()
    f=Path(pril.__file__).with_name('Demo.pdl')
    monkeypatch.setattr(pril.QFileDialog,'getOpenFileName',lambda *args:(str(f),''))
    w._pdl2_load()
    assert w.traj_tabs.currentIndex()==1 and w._hold_active
    w.code_start.click()
    for _ in range(10):
        w.sim_tick()
    assert not w._hold_active and r.joints[2]['angle']>0
    assert w.servo_table.item(2,3).text()!='—'
    w._pendant_hold()
    pos=r.joints[2]['angle']
    w.sim_tick()
    assert pos==r.joints[2]['angle']
    w.code_start.click()
    for _ in range(240):
        w.sim_tick()
    assert w._hold_active and r.cycles_done==1
    log=(w.log_dir/'rebel.log').read_text(encoding='utf-8')
    for phrase in ['Demo.pdl','START','HOLD','DELAY','Завершён цикл']:
        assert phrase in log


def test_preflight_both_sources(window):
    w=window
    r=w.get_current_robot()
    assert not w._validate_trajectory_segments()
    assert not any(rule['type']=='zone' for rule in r.rules)
    r.rules.append(dict(type='safe_zone_poly',enabled=True,value='-300 -500;800 -500;800 20;-300 20'))
    assert w._validate_trajectory_segments()
    w.mode_combo.setCurrentIndex(1)
    w.start_btn.click()
    assert w._hold_active
    w.code_start.click()
    assert w._hold_active and 'SIM-121' in w.pdl2_console.toPlainText()


def test_ros_aliases_stale_and_interlocks(window):
    w=window
    r=w.get_current_robot()
    w.runtime_mode_combo.setCurrentIndex(1)
    assert not w.drive.isEnabled()
    def sample(age):
        w.ros_state_worker._latest=JointStateSnapshot(
            ('joint_a3','joint_a1','joint_a4','joint_a2'),(.085,.5,.1,.2),
            (.025,.1,.2,.3),(),time.time(),time.monotonic()-age)
        w.sim_tick()
    sample(0)
    assert w._fresh and r.joints[2]['angle']==85
    assert r.joints[0]['angle']==pytest.approx(math.degrees(.5))
    assert r.r1c4_axes[2]['speed']==25
    assert w.axis_table.item(0,3).text()=='—'
    sample(.7)
    assert not w._fresh and '0,5' in w._feedback
    sample(3)
    assert 'Нет связи' in w._feedback
    w.runtime_mode_combo.setCurrentIndex(2)
    w.code_start.click()
    assert 'заблокированы' in w.pdl2_console.toPlainText() and w._hold_active
    w.runtime_mode_combo.setCurrentIndex(0)
    w.sim_tick()
    assert r.joints[2]['angle']==0 and not w.drive.isChecked()


def test_reference(window):
    w=window
    for term in ('ТоК','CURRENT'):
        w.util_search_edit.setText(term)
        assert w.util_list.currentItem().text()=='$MTR_CURR'
        assert 'Rated current' in [w.util_list.item(i).text() for i in range(w.util_list.count())]
    w.util_search_edit.setText('MOVE LINEAR TO')
    w.insert_example.click()
    assert 'MOVE LINEAR TO POS' in w.pdl2_editor.toPlainText()
    assert len(w._compile(w.pdl2_editor.toPlainText()))==5


def test_rule_edit_stops_running_program(window):
    w=window
    w.code_start.click()
    w.sim_tick()
    assert not w._hold_active
    w.rules_list.item(1).setCheckState(pril.Qt.Unchecked)
    w.sim_tick()
    assert w._hold_active and not w._plan


def test_speed_and_singularity(window):
    w=window
    r=w.get_current_robot()
    with pytest.raises(ValueError,match='V=90'):
        w._preflight(r,[((10.,0.,0.,0.),90,False)])
    r.rules.append(dict(type='singularity',enabled=True))
    with pytest.raises(ValueError,match='сингулярность'):
        w._preflight(r,[((10.,20.,0.,0.),70,False)])


def test_scada_inspector(window):
    from PyQt5.QtTest import QTest
    from scada_panel import AXES
    panel=window.scada_schema
    window.sim_tick()
    assert panel.history[-1][1]==tuple(a['curr'] for a in window.get_current_robot().r1c4_axes)
    for width in (780,1300):
        panel.resize(width,620)
        assert not panel.grab().isNull()
        assert len(panel.rows)==4
        QTest.mouseClick(panel,pril.Qt.LeftButton,pos=panel.rows[1].center().toPoint())
        assert panel.selected==1 and AXES[panel.selected][-1]=='53255619'
        QTest.keyClick(panel,pril.Qt.Key_Down)
        assert panel.selected==2


def test_scada_source_and_gap(window):
    w=window
    w.sim_tick()
    w.runtime_mode_combo.setCurrentIndex(1)
    w.sim_tick()
    history=w.scada_schema.history
    assert len(history)==1 and history[-1][1]==(None,)*4
    def receive(age):
        w.ros_state_worker._latest=JointStateSnapshot(
            ('J1','J2','J3','J4'),(.1,.2,.08,.3),(),(),time.time(),time.monotonic()-age)
        w.sim_tick()
    receive(.1)
    assert '/joint_states' in w.scada_sync.text() and history[-1][1][2]==80
    assert w.servo_table.item(2,2).text()=='—'
    receive(.9)
    assert history[-1][1]==(None,)*4 and '0,5' in w.scada_sync.text()
    receive(3)
    assert 'Нет связи' in w.scada_sync.text()
    w.runtime_mode_combo.setCurrentIndex(0)
    w.sim_tick()
    assert len(history)==1 and 'MuJoCo' in w.scada_sync.text()


def test_scada_overview_links(window):
    from PyQt5.QtTest import QTest
    w=window
    w.sim_tick()
    panel=w.scada_schema
    assert panel.overview
    for width,group in ((780,'drive_hits'),(1210,'rows'),(1420,'joint_hits')):
        for index in range(4):
            panel.resize(width,620)
            assert not panel.grab().isNull()
            rect=getattr(panel,group)[index]
            assert panel.rect().contains(rect.toAlignedRect())
            QTest.mouseClick(panel,pril.Qt.LeftButton,pos=rect.center().toPoint())
            assert not panel.overview and panel.selected==index
            assert 'Общая схема' in w.scada_switch.text()
            QTest.keyClick(panel,pril.Qt.Key_Escape)
            assert panel.overview
    QTest.keyClick(panel,pril.Qt.Key_Return)
    assert not panel.overview
    w.scada_switch.click()
    assert panel.overview
    w.runtime_mode_combo.setCurrentIndex(1)
    w.sim_tick()
    assert not w._fresh and not panel.grab().isNull()


def test_service_plan_persistence_and_separation(window,monkeypatch,tmp_path):
    from diagnostics import ServicePage, QDate
    w=window
    page=w.service
    page.plan.selectRow(0)
    assert page.due.date()==QDate.currentDate().addMonths(16)
    page.save.click()
    assert len(page.records)==1
    page.plan.selectRow(2)
    page.result.setCurrentIndex(1)
    page.save.click()
    assert len(page.records)==1
    page.note.setText('Проверить винт')
    page.save.click()
    page.result.setCurrentIndex(2)
    page.due.setDate(QDate.currentDate().addDays(3))
    page.save.click()
    assert len(page.records)==3
    assert page.plan.item(2,4).text()=='Замечание'
    restored=ServicePage(w)
    assert restored.records==page.records
    w.runtime_mode_combo.setCurrentIndex(1)
    assert not page.records and not page.history.rowCount()
    w.runtime_mode_combo.setCurrentIndex(0)
    assert len(page.records)==3
    output=tmp_path/'report.csv'
    monkeypatch.setattr(pril.QFileDialog,'getSaveFileName',lambda *args:(str(output),''))
    page.export.click()
    assert 'Проверить винт' in output.read_text(encoding='utf-8-sig')


def test_diagnostic_threshold_and_hold(window):
    w=window
    r=w.get_current_robot()
    w._hold_active=False
    w.drive.setChecked(True)
    w.diag_table.selectRow(2)
    j=r.joints[2]
    j['target']=j['angle']+6
    for _ in range(24):
        w._refresh_summary(r,True)
    assert 'Отставание' not in w.diag_state.text()
    w._refresh_summary(r,True)
    assert 'J3 · Отставание' in w.diag_state.text()
    assert 'GenOVR' in w.axis_action.text()
    w._hold_active=True
    w._refresh_summary(r,True)
    assert 'Отставание' not in w.diag_state.text()
    j.update(temp=42,load=95)
    w._refresh_summary(r,True)
    assert 'Нагрев' in w.axis_action.text() and 'Нагрузка' in w.axis_action.text()
    w.runtime_mode_combo.setCurrentIndex(1)
    w.sim_tick()
    assert w.mech_table.item(2,2).text()=='—'
    assert w.diag_table.item(2,2).text()=='—' and 'Нагрев' not in w.diag_state.text()


def test_service_overdue():
    from diagnostics import service_state
    rows=[('2025-01-03','Запланировано','2025-01-05')]
    assert service_state(rows,'2025-01-05')[2]=='Сегодня'
    assert service_state(rows,'2025-01-06')[2]=='Просрочено'


def test_overview_pendant(window):
    w=window
    r=w.get_current_robot()
    assert len(w.card_values)==3
    assert w.ov_start.isHidden() and w.ov_hold.isHidden()
    w.ov_rate.setValue(25)
    w.ov_steps['J3','+'].click()
    assert r.joints[2]['target']==pytest.approx(1.25)
    w.ov_rate.setValue(100)
    w.ov_drive.click()
    assert not w.drive.isChecked() and not w.ov_jog.isEnabled()
    w.ov_mode.setCurrentIndex(1)
    assert w.mode_combo.currentIndex()==1 and w.ov_jog.isHidden()
    w.ov_drive.click()
    assert w._hold_active and w.ov_start.isEnabled()
    w.ov_start.click()
    assert not w._hold_active and w.ov_hold.isEnabled()
    w.ov_hold.click()
    assert w._hold_active
    w.mode_combo.setCurrentIndex(2)
    assert w.ov_mode.currentIndex()==2 and w.ov_start.isEnabled()
    w._pendant_estop()
    assert not w.ov_drive.isEnabled() and not w.ov_start.isEnabled()
    for idx in (1,2):
        w.runtime_mode_combo.setCurrentIndex(idx)
        assert w.ov_controls.isHidden() and not w.drive.isEnabled()


def test_subsystem_trends(window):
    w=window
    w.sim_tick()
    assert len(w.trends)==8
    for i,plot in enumerate(w.trends):
        assert w.scada_tabs.widget(2+i//2).isAncestorOf(plot)
        assert not plot.grab().isNull()
    w.trend_selectors[1].setCurrentIndex(2)
    assert w.diag_table.currentRow()==2 and w.trend_axis==2
    assert all(c.currentIndex()==2 for c in w.trend_selectors)
    assert 'предела' in w.axis_details.text()
    def last(kind,index):
        return w.samples.series(kind,2,index,time.monotonic())[-1][1]
    assert last('air',0)==5.5
    assert last('encoder',0)==w.get_current_robot().joints[2]['angle']
    w.runtime_mode_combo.setCurrentIndex(1)
    assert not w.samples.frames
    def receive(age):
        w.ros_state_worker._latest=JointStateSnapshot(
            ('J1','J2','J3','J4'),(.1,.2,.08,.3),(.1,.2,.02,.1),(),time.time(),time.monotonic()-age)
        w.sim_tick()
    receive(0)
    assert last('mechanics',0)==20 and last('encoder',0)==80
    assert all(last(kind,index) is None for kind,index in (
        ('servo',0),('servo',1),('air',0),('air',1),('mechanics',1),('encoder',1)))
    receive(2.5)
    assert last('encoder',0) is None


def test_jog_time_override_and_release(window):
    from PyQt5.QtTest import QTest
    w=window
    r=w.get_current_robot()
    j=r.joints[2]
    assert w.sim_timer.interval()/1000==pril.SIM_DT
    w.gen_ovr_slider.setValue(10)
    assert w.ov_rate.value()==10
    for button in (w.pendant_sliders['J3'],w.ov_steps['J3','+']):
        start=w.physics.data.ctrl[2]*1000
        QTest.mousePress(button,pril.Qt.LeftButton)
        for _ in range(10):
            w.sim_tick()
        assert j['target']==pytest.approx(start+5.)
        w.ov_rate.setValue(20)
        for _ in range(10):
            w.sim_tick()
        QTest.mouseRelease(button,pril.Qt.LeftButton)
        assert j['target']==pytest.approx(start+15.)
        w.sim_tick()
        assert j['target']==pytest.approx(start+15.)
        assert w.pendant_jog_edits['J3'].text()==f"{j['angle']:.3f}"
        w.ov_rate.setValue(10)
    w.gen_ovr_slider.setValue(100)
    button=w.ov_steps['J3','−']
    QTest.mousePress(button,pril.Qt.LeftButton)
    for _ in range(20):
        w.sim_tick()
    assert j['target']==-50
    w.ov_drive.click()
    assert w._jog is None
    QTest.mouseRelease(button,pril.Qt.LeftButton)
    assert not w.drive.isChecked()


def test_manual_rates_geometry():
    extended=pril.manual_rates(0,100)
    assert math.radians(extended[0])*(pril.L1+pril.L2)==pytest.approx(250)
    assert math.radians(extended[1])*pril.L2==pytest.approx(250)
    assert pril.manual_rates(130,100)[0]>extended[0]
    assert pril.manual_rates(0,50)==pytest.approx([v/2 for v in extended])


def test_export_graphs(window,tmp_path,monkeypatch):
    from PyQt5.QtGui import QImage
    w=window
    w.sim_tick()
    path=tmp_path/'график'
    monkeypatch.setattr(pril.QFileDialog,'getSaveFileName',lambda *args:(str(path),''))
    for i in range(2,6):
        page=w.scada_tabs.widget(i)
        button=next(b for b in page.findChildren(pril.QPushButton) if b.menu())
        for k,action in enumerate(button.menu().actions()):
            path=tmp_path/f'график-{i}-{k}'
            action.trigger()
            assert not QImage(str(path)+'.png').isNull()
    path=tmp_path/'power'
    next(b for b in w.energy_tabs.widget(0).findChildren(pril.QPushButton)
         if b.text()=='Сохранить PNG').click()
    assert not QImage(str(path)+'.png').isNull()
    path=tmp_path/'scada'
    w.scada_switch.click()
    w.scada_schema.grab()
    w.scada_save.click()
    assert not QImage(str(path)+'.png').isNull()


def test_jog_focus_loss_and_stop(window):
    from PyQt5.QtTest import QTest
    w=window
    b=w.ov_steps['J1','+']
    QTest.mousePress(b,pril.Qt.LeftButton)
    w.sim_tick()
    assert w._jog is not None
    w.eventFilter(b,pril.QEvent(pril.QEvent.WindowDeactivate))
    assert w._jog is None
    j=w.get_current_robot().joints[0]
    value=j['target']
    w.sim_tick()
    assert j['target']==value
    QTest.mouseRelease(b,pril.Qt.LeftButton)
    QTest.mousePress(b,pril.Qt.LeftButton)
    w._pendant_estop()
    assert w._jog is None
    QTest.mouseRelease(b,pril.Qt.LeftButton)
    w.sim_tick()
    assert j['angle']==j['target']


def test_speed2_from_editor(window,monkeypatch,tmp_path):
    w=window
    source=Path(pril.__file__).with_name('speed2.pdl').read_text(encoding='utf-8')
    path=tmp_path/'speed2.pdl'
    original=tmp_path/'ax_log_joints.txt'
    original.write_text('original')
    path.write_text(source.replace('ax_log_joints.txt',r'C:\Users\Operator\Рабочий стол\ax_log_joints.txt'),
                    encoding='utf-8-sig')
    monkeypatch.setattr(pril.QFileDialog,'getOpenFileName',lambda *args:(str(path),''))
    w._pdl2_load()
    assert w.pdl2_console.toPlainText().startswith('Проверено')
    assert not list(w.log_dir.glob('PDL_*')) and w._hold_active
    w.code_start.click()
    r=w.get_current_robot()
    for _ in range(120):
        w.sim_tick()
        if w.pdl_folder and len((w.pdl_folder/original.name).read_text().splitlines())>6:
            break
    output=w.pdl_folder/original.name
    assert output.parent.parent==w.log_dir
    w._pendant_hold()
    captured=output.read_bytes()
    for _ in range(10):
        w.sim_tick()
    assert output.read_bytes()==captured
    w.code_start.click()
    for _ in range(1100):
        w.sim_tick()
        if w._hold_active:
            break
    assert r.cycles_done==1 and w._hold_active
    assert original.read_text()=='original'
    lines=output.read_text().splitlines()
    assert lines[0]=='Cycle, Sample, J1, Curr'
    rows=[list(map(float,row.split(','))) for row in lines[1:]]
    assert {row[0] for row in rows}=={1,2,3,4,5}
    for n in range(1,6):
        group=[row for row in rows if row[0]==n]
        assert [x[1] for x in group]==list(range(1,len(group)+1))
        assert group[0][2]>85 and group[-1][2]<=-89.8999
        assert len({x[3] for x in group})>5
    w.code_start.click()
    w.sim_tick()
    assert w.pdl_folder!=output.parent
    w.pdl2_editor.setPlainText(source)
    assert w._hold_active and not w._plan


def test_pdl_language_and_limits(window):
    w=window
    def program(body):
        return "PROGRAM x PROG_ARM=1\nCONST a=10\nVAR i,j: INTEGER\nBEGIN\n"+body+"\nEND x"
    plan=w._compile(program('FOR i := 1 TO 2 DO\nFOR j := 2 DOWNTO 1 DO\nMOVE TO {i*a,j,0,0}\nENDFOR\nENDFOR\nDELAY(500)'))
    assert [q[:2] for q,_,_ in plan if q]==[(10,2),(10,1),(20,2),(20,1)]
    assert plan[-1]==(None,.5,False)
    with pytest.raises(ValueError,match='SIM-131'):
        w._compile(program('MOVE TO {0,0}').replace('ARM=1','ARM=2'))
    with pytest.raises(SyntaxError,match='ENDIF'):
        w._compile(program('IF TRUE THEN\nMOVE TO {0,0}'))
    with pytest.raises(SyntaxError,match='метка'):
        w._compile(program('GOTO missing'))
    with pytest.raises(ValueError,match='SIM-133'):
        w._compile(program('again:: GOTO again'))
    with pytest.raises(ValueError,match='SIM-101'):
        w._compile(program('MOVE JOINT TO {0,0,151,0}'))
    with pytest.raises(ValueError,match='индекс'):
        w._compile(program('i := ARM_JNTP(1)[5]'))
    with pytest.raises(ValueError,match='SIM-132'):
        w._compile(program("OPEN FILE i ('../pril.py','W')"))
    assert not list(w.log_dir.glob('PDL_*'))


def test_pdl_runtime_branch_checks_limits(window):
    w=window
    w.pdl2_editor.setPlainText('''PROGRAM test PROG_ARM=1
BEGIN
MOVE TO {1,1,1,1}
IF $CRNT_DATA[1].MTR_CURR[1] > 0 THEN
    MOVE TO {900,0,0,0}
ENDIF
END test''')
    w.code_start.click()
    for _ in range(150):
        w.sim_tick()
        if w._hold_active:
            break
    assert w._hold_active and 'SIM-101' in w.pdl2_console.toPlainText()
