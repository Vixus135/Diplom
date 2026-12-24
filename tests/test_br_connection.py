import unittest
from unittest.mock import patch, Mock
import threading
import time
import br_connection as b
from comau_telemetry import Frame, PdoImages, BusDiagnostics, encode

class MonitorTests(unittest.TestCase):
    def test_mode_fields(self):
        src={"pdo":{"comau_to_plc":dict.fromkeys(range(19)), "plc_to_comau":dict.fromkeys(range(19))}}
        for mode, count in [(1,19),(2,38)]:
            data=b.filtered(src,mode)
            self.assertEqual(sum(map(len,data["pdo"].values())),count)
            self.assertFalse(data["commands_enabled"])
        with self.assertRaises(ValueError):
            b.filtered(src,0)

    def test_ping_no_shell(self):
        with patch.object(b.subprocess,"run",return_value=Mock(returncode=0,stdout=b"TTL=63")) as run:
            self.assertEqual(b.ping("192.0.2.1"),"OK")
            self.assertNotIn("shell",run.call_args.kwargs)
        with patch.object(b.subprocess,"run",side_effect=FileNotFoundError()):
            self.assertEqual(b.ping("192.0.2.1"),"недоступен")

    def test_ping_before_bind_icmp_blocked_still_reads_no_ros(self):
        order=[]
        stop=threading.Event()
        tx=tuple(range(19))
        rx=tuple(range(19,38))
        frame=encode(Frame(1,2,0,rx[7:11],PdoImages(tx,rx),BusDiagnostics(31,12,0,500)))
        class Reader:
            def __init__(self,local,port,gate):
                self.gate=gate
                order.append("bind")
            def poll(self):
                self.gate.ingest(frame,"192.0.2.1",time.monotonic())
            def close(self):
                order.append("close")
        got=[]
        def emit(msg,data):
            if data:
                got.append(data)
                stop.set()
        with patch.object(b,"ping",side_effect=lambda _:order.append("ping") or "нет ответа"),patch.object(b,"UDPReceiver",Reader),patch.object(b,"Publisher",side_effect=ImportError("no ROS")):
            b.monitor(1,stop,emit,{"plc_ip":"192.0.2.1","bind_ip":"192.0.2.2"})
        self.assertEqual(order,["ping","bind","close"])
        self.assertEqual(list(got[0]["pdo"]),["comau_to_plc"])
        self.assertFalse(got[0]["module_ok"])
        self.assertTrue(got[0]["bus_diagnostics"]["cycle_ok"])
        self.assertFalse(got[0]["sample_valid"])

    def test_no_sim_or_mock_network(self):
        with patch.object(b.threading,"Thread") as t:
            c=b.Connection()
            c.select(0)
            c.select(1,True)
            c.select(2,True)
            t.assert_not_called()

    def test_cancel_during_ping(self):
        stop=threading.Event()
        with patch.object(b,"ping",side_effect=lambda _:stop.set()),patch.object(b,"UDPReceiver") as reader:
            b.monitor(2,stop,lambda *_:None,{"plc_ip":"192.0.2.1"})
            reader.assert_not_called()

    def test_address_validation(self):
        for addr in ["localhost","127.0.0.1","0.0.0.0","example.org","192.0.2.1 & echo hello"]:
            with self.assertRaises(ValueError):
                b.plc_address({"plc_ip":addr})

    def test_clean_switch(self):
        started=threading.Event()
        events=[]
        def monitor(mode,stop,emit,cfg):
            events.append(mode)
            if mode==1:
                started.set()
                stop.wait(1)
                emit("old",None)
            else:
                emit("new",None)
        with patch.object(b,"monitor",monitor):
            c=b.Connection()
            c.select(1)
            self.assertTrue(started.wait(1))
            c.select(2)
            self.assertEqual(c.updates.get(timeout=1)[0],"new")
            c.select(0)
            self.assertEqual(events,[1,2])
