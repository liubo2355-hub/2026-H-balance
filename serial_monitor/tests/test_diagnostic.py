import base64
import binascii
import csv
import io
from pathlib import Path
import struct
import sys
import tempfile
import threading
import unittest
from urllib.request import urlopen

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from diagnostic import decode_diagnostic, DIAG_FIELDS
from server import FrameParser, Monitor, Handler, ThreadingHTTPServer
from test_monitor import frame

def diagnostic(sample=1, elapsed=17, start=1000, dropped=0):
    body=struct.pack('<7I4H15h',start+elapsed+5,start+elapsed,9999,elapsed,sample,dropped,0,
        sample%65536,20,5,0x700,10,20,210,1200,250,100,100,3920,4020,50,25,10,0,200,200)
    return 'D3,'+base64.b64encode(body+struct.pack('<H',binascii.crc_hqx(body,0xffff))).decode()

class DiagnosticTests(unittest.TestCase):
    def test_mixed_split_crc_and_recovery(self):
        text=(frame()+';\r\n'+diagnostic()+';\r\n'+frame(100)+';').encode()
        parser=FrameParser();rows=[];bad=0
        for i in range(0,len(text),7):
            new,errors=parser.feed(text[i:i+7]);rows.extend(new);bad+=errors
        self.assertEqual(bad,0);self.assertEqual(len(rows),3)
        self.assertEqual(rows[1][1]['profile_velocity'],21)
        corrupt=diagnostic();corrupt=corrupt[:8]+('A' if corrupt[8]!='A' else 'B')+corrupt[9:]
        rows,bad=parser.feed((corrupt+';D3,invalid!;D3,AAAA;'+diagnostic()+';').encode())
        self.assertEqual(bad,3);self.assertEqual(len(rows),1)

    def test_storage_counts_restart_and_csv_roundtrip(self):
        with tempfile.TemporaryDirectory() as folder:
            m=Monitor(Path(folder));m.new_session('test','test')
            try:
                text=frame()+';'+diagnostic()+';'+diagnostic(3,61,dropped=1)+';'+frame(100)+';'
                m.ingest(text.encode(),FrameParser());s=m.status()
                self.assertEqual(s['count'],2) # D3 does not inflate legacy/error statistics.
                self.assertEqual(s['diagnostic']['count'],2)
                self.assertEqual(s['diagnostic']['missing'],1)
                self.assertEqual(s['diagnostic']['latest']['firmware_dropped'],1)
                self.assertAlmostEqual(s['diagnostic']['rate_hz'],1000/44)
                m.ingest((diagnostic(1,17,start=2000)+';').encode(),FrameParser())
                self.assertEqual(m.diag_missing,1)
                exported=m.diag_path.read_bytes();raw=m.raw_path.read_bytes()
                rows=list(csv.DictReader(io.StringIO(exported.decode('utf-8-sig'))))
                self.assertEqual(len(rows),3);self.assertEqual(float(rows[0]['reference_position']),12)
                self.assertTrue(all(k in rows[0] for k in DIAG_FIELDS))
                m.import_data(exported)
                self.assertEqual(m.diag_count,3);self.assertEqual(m.count,0)
                m.import_data(raw)
                self.assertEqual(m.diag_count,3);self.assertEqual(m.count,2)
            finally:m.stop()

    def test_diagnostic_http_export(self):
        with tempfile.TemporaryDirectory() as folder:
            m=Monitor(Path(folder));m.new_session('test','test')
            server=ThreadingHTTPServer(('127.0.0.1',0),Handler);server.monitor=m
            thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
            try:
                m.ingest((diagnostic()+';').encode(),FrameParser())
                with urlopen(f'http://127.0.0.1:{server.server_port}/api/export/diagnostic') as response:
                    text=response.read().decode('utf-8-sig')
                    self.assertIn('_diagnostic.csv',response.headers['Content-Disposition'])
                self.assertEqual(len(list(csv.DictReader(io.StringIO(text)))),1)
            finally:
                server.shutdown();server.server_close();thread.join();m.stop()

if __name__=='__main__':unittest.main()
