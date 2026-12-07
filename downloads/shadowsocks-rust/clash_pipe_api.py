"""Use the already-running Clash instance's local named-pipe API."""
from pathlib import Path
import http.client
import io
import json
import os
import threading
import yaml

PIPE_PATH = r'\\.\pipe\MihomoParty\mihomo-admin-Angelina-9196'
RUNTIME_PATH = Path(r'C:\Users\Angelina\AppData\Roaming\mihomo-party\work\config.yaml')

class PipeSocket:
    def __init__(self, raw):
        self.raw = raw
    def makefile(self, mode):
        return io.BufferedReader(self.raw)

def request(method, path, data=None):
    watchdog = threading.Timer(10, lambda: os._exit(124))
    watchdog.start()
    try:
        runtime = yaml.safe_load(RUNTIME_PATH.read_text(encoding='utf-8-sig'))
        token = runtime.get('secret', '')
        body = b'' if data is None else json.dumps(data, ensure_ascii=False).encode('utf-8')
        headers = [method + ' ' + path + ' HTTP/1.1', 'Host: localhost', 'Connection: close']
        if token:
            headers.append('Authorization: Bearer ' + token)
        if data is not None:
            headers += ['Content-Type: application/json', 'Content-Length: ' + str(len(body))]
        raw = open(PIPE_PATH, 'r+b', buffering=0)
        raw.write(('\r\n'.join(headers) + '\r\n\r\n').encode('ascii') + body)
        response = http.client.HTTPResponse(PipeSocket(raw))
        response.begin()
        payload = response.read()
        status = response.status
        response.close()
        if payload:
            try:
                payload = json.loads(payload)
            except json.JSONDecodeError:
                payload = payload.decode('utf-8', errors='replace')
        else:
            payload = None
        return status, payload
    finally:
        watchdog.cancel()
