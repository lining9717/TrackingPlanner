import http.server
import socketserver
import subprocess
import urllib.parse
import json
import os
import sys
import time

PORT = 8888

class ThreadingTCPServer(socketserver.ThreadingMixIn, socketserver.TCPServer):
    allow_reuse_address = True
    daemon_threads = True

class SimulationHandler(http.server.SimpleHTTPRequestHandler):
    def do_GET(self):
        # 解析 URL 参数
        parsed_path = urllib.parse.urlparse(self.path)
        
        # API 接口：/run_simulation?width=100&height=100
        if parsed_path.path == '/run_simulation':
            query_params = urllib.parse.parse_qs(parsed_path.query)
            
            # 获取宽和高，默认 50x50
            width = query_params.get('width', ['50'])[0]
            height = query_params.get('height', ['50'])[0]
            
            try:
                # 确保是整数
                w = int(width)
                h = int(height)
                
                print(f"Request: Running simulation with size: {w}x{h}")
                
                # 确定 exe 路径
                cwd = os.getcwd()
                exe_name = "tracking_planner.exe"
                exe_path = os.path.join(cwd, exe_name)
                
                if not os.path.exists(exe_path):
                    print(f"Error: {exe_path} not found!")
                    raise FileNotFoundError(f"{exe_name} not found in {cwd}")

                # 运行命令: tracking_planner.exe [width] [height]
                # 注意：确保 maps 目录存在
                if not os.path.exists(os.path.join(cwd, "maps")):
                    os.makedirs(os.path.join(cwd, "maps"))

                print(f"Executing: {exe_path} {w} {h}")
                start_time = time.time()
                try:
                    # 增加 10 秒超时限制，防止卡死
                    result = subprocess.run([exe_path, str(w), str(h)], capture_output=True, text=True, cwd=cwd, timeout=10)
                    duration = time.time() - start_time
                    
                    if result.returncode == 0:
                        # Double check if file exists and is not empty
                        js_path = os.path.join(cwd, "simulation_data.js")
                        if os.path.exists(js_path) and os.path.getsize(js_path) > 0:
                            print(f"Success! Duration: {duration:.2f}s")
                            self.send_response(200)
                            self.send_header('Content-type', 'application/json')
                            self.end_headers()
                            self.wfile.write(json.dumps({"status": "success", "message": "Simulation finished"}).encode())
                        else:
                            print("Error: simulation_data.js missing or empty")
                            self.send_response(500)
                            self.send_header('Content-type', 'application/json')
                            self.end_headers()
                            self.wfile.write(json.dumps({"status": "error", "message": "Data file generation failed"}).encode())
                    else:
                        print(f"Failed! Return code: {result.returncode}")
                        print(f"Stderr: {result.stderr}")
                        self.send_response(500)
                        self.send_header('Content-type', 'application/json')
                        self.end_headers()
                        self.wfile.write(json.dumps({"status": "error", "message": result.stderr}).encode())
                except subprocess.TimeoutExpired:
                    print("Error: Simulation timed out!")
                    self.send_response(504) # Gateway Timeout
                    self.send_header('Content-type', 'application/json')
                    self.end_headers()
                    self.wfile.write(json.dumps({"status": "error", "message": "Simulation timed out"}).encode())
                    
            except Exception as e:
                print(f"Exception: {str(e)}")
                self.send_response(500)
                self.send_header('Content-type', 'application/json')
                self.end_headers()
                self.wfile.write(json.dumps({"status": "error", "message": str(e)}).encode())
                
            return

        # 禁用缓存
        if self.path.endswith('.js') or self.path.endswith('.html'):
            self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate')
            
        return http.server.SimpleHTTPRequestHandler.do_GET(self)

print(f"Starting server on port {PORT}...")
print(f"Current working directory: {os.getcwd()}")

try:
    with ThreadingTCPServer(("", PORT), SimulationHandler) as httpd:
        print("Serving forever. Press Ctrl+C to stop.")
        httpd.serve_forever()
except OSError as e:
    print(f"Error starting server: {e}")
    # 尝试其它端口? 不，保持 8000 简单
    sys.exit(1)
except KeyboardInterrupt:
    print("\nServer stopped.")
