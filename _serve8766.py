import http.server, socketserver, os
os.chdir(r'C:\Users\ben\Documents\Arkos\HT-15_firmware')
print('serving on 8766', flush=True)
with socketserver.TCPServer(('0.0.0.0', 8766), http.server.SimpleHTTPRequestHandler) as httpd:
    httpd.serve_forever()
