import csv
import io
import json
from pathlib import Path
import re
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch
from urllib.request import Request, urlopen
from urllib.error import HTTPError

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from server import FrameParser, Monitor, Handler, ThreadingHTTPServer, FIELDS


def frame(t=0, pos=0, error=0, samples=1, violations=0):
    v = [0.0] * 52
    v[0], v[1] = 39.2, 39.2
    v[2], v[8], v[47] = pos, pos+error, error
    v[6], v[26], v[27], v[28], v[29], v[32] = 1,5,1,1,1,7
    v[41], v[46], v[50], v[51] = t,t,samples,violations
    return ','.join(str(x) for x in v)


class ParserTests(unittest.TestCase):
    def test_split_and_coalesced(self):
        p=FrameParser(); raw=frame()
        self.assertEqual(p.feed(raw[:31].encode()), ([],0))
        result,bad=p.feed((raw[31:]+';\r\n'+frame(100)+';').encode())
        self.assertEqual(len(result),2);self.assertEqual(bad,0)
        self.assertEqual(result[1][1][41],100)

    def test_invalid_and_long_input_recovers(self):
        p=FrameParser()
        data=('boot log;'+frame().replace('39.2','nan',1)+';'+'x'*17000+';'+frame()+';').encode()
        rows,bad=p.feed(data)
        self.assertEqual(bad,3);self.assertEqual(len(rows),1)

    def test_firmware_channel_order(self):
        source=Path(__file__).resolve().parents[2]/'user_driver'/'uart.c'
        actual=re.findall(r'\{"(\w+)", offsetof',source.read_text(encoding='utf-8'))
        self.assertEqual(FIELDS,actual)

    def test_old_and_new_bias_channels(self):
        p=FrameParser()
        old=frame(); new=old+',0.2,10.0,3,0'
        rows,bad=p.feed((old+';'+new+';'+old+',,,,;').encode())
        self.assertEqual(bad,0)
        self.assertEqual(rows[0][1][52:],[None]*4)
        self.assertEqual(rows[1][1][52:],[.2,10,3,0])
        self.assertEqual(rows[2][1][52:],[None]*4)
        self.assertTrue(all(len(v)==len(FIELDS) for _,v in rows))
        _,bad=p.feed((old+',0.2,10,3;'+old+',nan,10,3,0;'+old+',0.2,,3,0;').encode())
        self.assertEqual(bad,3)


class MonitorTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory()
        self.m=Monitor(Path(self.tmp.name))

    def tearDown(self):
        self.m.stop();self.tmp.cleanup()

    def test_metrics_and_roundtrip(self):
        raw=';\n'.join([frame(0,error=3,samples=100,violations=20),frame(100,error=12,samples=105,violations=21),frame(200,error=-16,samples=110,violations=22)])
        self.m.import_data(raw.encode())
        s=self.m.status();self.assertEqual(s['count'],3)
        self.assertEqual(s['stats']['peak'],16)
        self.assertAlmostEqual(s['stats']['over10'],2/3)
        self.assertEqual(s['stats']['controller_n'],10)
        self.assertAlmostEqual(s['stats']['controller_over15'],.2)
        self.assertEqual(s['stats']['n'],3)
        exported=self.m.csv_path.read_bytes()
        old=self.m.session['id']
        self.m.import_data(exported)
        self.assertNotEqual(old,self.m.session['id'])
        self.assertEqual(self.m.status()['stats'],s['stats'])
        self.assertTrue((Path(self.tmp.name)/(old+'.csv')).exists())

    def test_bias_csv_roundtrip_and_legacy_header(self):
        self.m.import_data((frame()+',0.2,10,3,0;').encode())
        exported=self.m.csv_path.read_bytes()
        self.m.import_data(exported)
        self.assertEqual(self.m.rows[-1]['v'][52:],[.2,10,3,0])
        legacy=io.StringIO(); writer=csv.writer(legacy)
        writer.writerow(['received_at','sample_index','plot_time_s',*FIELDS[:52]])
        writer.writerow(['test',1,0,*frame().split(',')])
        self.m.import_data(legacy.getvalue().encode())
        self.assertEqual(self.m.rows[-1]['v'][52:],[None]*4)
        exported=self.m.csv_path.read_bytes()
        self.m.import_data(exported)
        self.assertEqual(self.m.rows[-1]['v'][52:],[None]*4)

    def test_restart_duplicates_and_wrap(self):
        self.m.import_data((';'.join([frame(2**32-50,samples=10),frame(50,samples=15),frame(60,samples=15),frame(0,samples=1),frame(100,samples=6)])+';').encode())
        s=self.m.status()
        self.assertAlmostEqual(s['duration'],.31)
        self.assertEqual(s['resets'],1)
        self.assertEqual(s['stats']['n'],4)
        self.assertEqual(s['stats']['controller_n'],10)

    def test_bad_import_does_not_destroy_recording(self):
        self.m.import_data((frame()+';').encode())
        ident=self.m.session['id']
        with self.assertRaises(ValueError):self.m.import_data(b'not a frame')
        self.assertEqual(self.m.session['id'],ident)

    def test_serial_chunks_and_disconnect(self):
        class Port:
            device='COM_TEST'
        class FakeSerial:
            def __init__(self,**kwargs):
                self.parts=[frame()[:40].encode(),(frame()[40:]+';\n'+frame(100)+';').encode()]
            def open(self):pass
            def close(self):pass
            @property
            def in_waiting(self):return 128
            def read(self,n):
                if self.parts:return self.parts.pop(0)
                raise OSError('unplugged')
        with patch('server.list_ports.comports',return_value=[Port()]),patch('server.serial.Serial',FakeSerial):
            self.m.connect('COM_TEST',115200)
            self.m.thread.join(2)
        self.assertEqual(self.m.status()['count'],2)
        self.assertEqual(self.m.state,'error')
        self.assertIn('unplugged',self.m.error)
        self.assertEqual(len(list(csv.reader(io.StringIO(self.m.csv_path.read_text(encoding='utf-8-sig'))))),3)

    def test_http_import_export_and_origin(self):
        http=ThreadingHTTPServer(('127.0.0.1',0),Handler);http.monitor=self.m
        thread=threading.Thread(target=http.serve_forever,daemon=True);thread.start()
        url=f'http://127.0.0.1:{http.server_port}'
        try:
            req=Request(url+'/api/import',data=(frame()+';').encode(),method='POST')
            with urlopen(req) as r:self.assertEqual(json.load(r)['count'],1)
            with urlopen(url+'/api/frames?since=0') as r:self.assertEqual(len(json.load(r)['rows']),1)
            with urlopen(url+'/api/export/raw') as r:self.assertIn(frame().encode(),r.read())
            with self.assertRaises(HTTPError) as e:
                urlopen(Request(url+'/api/demo',data=b'{}',headers={'Origin':'https://example.com'},method='POST'))
            self.assertEqual(e.exception.code,403)
        finally:
            http.shutdown();http.server_close();thread.join(2)


if __name__=='__main__':unittest.main()
