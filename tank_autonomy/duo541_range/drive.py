"""Read-only visualizer plus optional unmodified game server."""
from spatial import *
import base64,sys,runpy,threading,os
from urllib.request import urlopen
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
def page():
    return (ROOT/'template.html').read_text(encoding='utf8').replace('__FOREST__',(ROOT/'forest.json').read_text(encoding='utf8')).replace('__TERRAIN__',(ROOT/'terrain.json').read_text(encoding='utf8')).replace('__DATA__',json.dumps(read('replay.json'),ensure_ascii=False).replace('<',r'\u003c')).replace('__METRICS__',json.dumps(read('metrics.json'))).replace('__IMAGE__',base64.b64encode((ROOT/'bg.jpg').read_bytes()).decode())
def main():
    html=page()
    if '--export' in sys.argv:
        (ROOT/'duo541.html').write_text(html,encoding='utf8');return
    model=read('forest.json')
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args):pass
        def do_GET(self):
            if self.path=='/':data=html;kind='text/html'
            elif self.path=='/live':
                try:
                    with urlopen('http://127.0.0.1:5000/health',timeout=.65) as r: h=json.load(r)
                    q=live(model,h) if h.get('version')=='drive541' else {'reason':'studio541 연결 확인 필요'}
                except (ValueError,KeyError,TypeError,OSError,AttributeError):q={'reason':'studio541 응답 대기'}
                data=json.dumps(q,ensure_ascii=False);kind='application/json'
            else:self.send_error(404);return
            body=data.encode()
            self.send_response(200);self.send_header('Content-Type',kind+'; charset=utf-8')
            self.send_header('Content-Length',str(len(body)));self.send_header('Cache-Control','no-store')
            self.end_headers();self.wfile.write(body)
    with ThreadingHTTPServer(('127.0.0.1',5419),Handler) as http:
        print('두 관점 지도 http://127.0.0.1:5419  |  실시간 탭 선택',flush=True)
        if '--attach' in sys.argv:
            try:http.serve_forever()
            except KeyboardInterrupt:pass
            return
        studio=ROOT.parent/'studio541'
        if not (studio/'drive.py').is_file():raise SystemExit('duo541과 studio541을 같은 상위 폴더에 두세요.')
        threading.Thread(target=http.serve_forever,daemon=True).start()
        sys.path.insert(0,str(studio));os.chdir(studio)
        try:runpy.run_path(str(studio/'drive.py'),run_name='__main__')
        finally:http.shutdown()
if __name__=='__main__':main()
