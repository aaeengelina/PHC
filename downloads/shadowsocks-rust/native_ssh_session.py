"""Temporary native-SSH command session for this VPS diagnosis.
The SSH client reads authentication directly from the visible Windows console.
No password is accepted by this program, stored, or sent to Codex.
"""
import argparse
import json
import os
from pathlib import Path
import queue
import re
import secrets
import subprocess
import threading
import time


def write_json(path, data):
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf-8')
    temporary.replace(path)


def run_session(session_dir):
    session_dir.mkdir(parents=True, exist_ok=True)
    state_path = session_dir / 'state.json'
    nonce = secrets.token_hex(12)
    state = {'state': 'waiting_for_auth', 'pid': os.getpid()}
    write_json(state_path, state)
    print('VPS diagnostic session - 192.129.160.202:10371', flush=True)
    print('Enter the VPS root password only at the SSH prompt below.', flush=True)
    print('The password is NOT saved. Codex will execute the diagnostic commands.', flush=True)
    print('Keep this window open until the diagnosis finishes. Ctrl+C closes it.', flush=True)
    ssh_path = str(Path(os.environ.get('SystemRoot', r'C:\Windows')) / 'System32' / 'OpenSSH' / 'ssh.exe')
    args = [ssh_path, '-T', '-o', 'StrictHostKeyChecking=yes', '-o', 'Compression=no',
            '-o', 'ServerAliveInterval=20', '-o', 'ServerAliveCountMax=3',
            '-o', 'ConnectTimeout=10', '-o', 'NumberOfPasswordPrompts=2',
            '-p', '10371', 'root@192.129.160.202', '/bin/sh']
    process = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    state['ssh_pid'] = process.pid
    write_json(state_path, state)
    incoming = queue.Queue()

    def read_output():
        try:
            for line in iter(process.stdout.readline, b''):
                incoming.put(line)
        finally:
            incoming.put(None)

    threading.Thread(target=read_output, daemon=True).start()

    def send(command):
        process.stdin.write(command.encode('utf-8'))
        process.stdin.flush()

    def next_line(deadline):
        while time.monotonic() < deadline:
            if (session_dir / 'stop').exists():
                raise InterruptedError('Session stopped by Codex.')
            try:
                line = incoming.get(timeout=0.25)
            except queue.Empty:
                continue
            if line is None:
                raise ConnectionError('SSH session closed before completing the command.')
            return line
        raise TimeoutError('SSH operation timed out.')

    try:
        ready_marker = ('__READY_' + nonce + '__').encode('ascii')
        send("printf '%s\\n' '" + ready_marker.decode('ascii') + "'\n")
        deadline = time.monotonic() + 300
        while ready_marker not in next_line(deadline):
            pass
        state['state'] = 'ready'
        write_json(state_path, state)
        print('\nAuthenticated. Codex can now run the pending diagnostics.', flush=True)
        idle_start = time.monotonic()
        while process.poll() is None:
            if (session_dir / 'stop').exists():
                break
            pending = sorted(p for p in session_dir.glob('*.request.json')
                             if not (session_dir / p.name.replace('.request.json', '.response.json')).exists())
            if not pending:
                if time.monotonic() - idle_start > 600:
                    break
                time.sleep(0.25)
                continue
            request_path = pending[0]
            request = json.loads(request_path.read_text(encoding='utf-8'))
            job_id = str(request['id'])
            if not re.fullmatch(r'[A-Za-z0-9_-]+', job_id):
                raise ValueError('Invalid job identifier.')
            state.update(state='running', job=job_id)
            write_json(state_path, state)
            print('Running diagnostic ' + job_id + ' ...', flush=True)
            begin = ('__BEGIN_' + nonce + '_' + job_id + '__').encode('ascii')
            end = ('__END_' + nonce + '_' + job_id + '__:').encode('ascii')
            command = request['command']
            wrapped = ("printf '%s\\n' '" + begin.decode('ascii') + "'\n(\n" + command
                       + "\n) 2>&1\n__codex_status=$?\nprintf '\\n%s:%s\\n' '"
                       + end.decode('ascii')[:-1] + "' \"$__codex_status\"\n")
            send(wrapped)
            deadline = time.monotonic() + float(request.get('timeout', 30))
            while begin not in next_line(deadline):
                pass
            start = time.monotonic()
            total_bytes = 0
            output_parts = []
            result = {'id': job_id}
            try:
                while True:
                    line = next_line(deadline)
                    if line.startswith(end):
                        result['exit_code'] = int(line[len(end):].strip())
                        break
                    total_bytes += len(line)
                    if request.get('kind') != 'throughput' and sum(map(len, output_parts)) < 65536:
                        output_parts.append(line)
            except (TimeoutError, ConnectionError) as error:
                result.update(error=str(error), exit_code=None)
                process.terminate()
            elapsed = time.monotonic() - start
            result.update(bytes_received=total_bytes, elapsed_seconds=round(elapsed, 6),
                          bytes_per_second=round(total_bytes / max(elapsed, 0.000001), 2))
            if request.get('kind') != 'throughput':
                result['output'] = b''.join(output_parts).decode('utf-8', errors='replace')
            write_json(session_dir / (job_id + '.response.json'), result)
            print('Finished ' + job_id + '.', flush=True)
            if 'error' in result:
                raise ConnectionError(result['error'])
            state.update(state='ready', job=None)
            write_json(state_path, state)
            idle_start = time.monotonic()
    except (KeyboardInterrupt, InterruptedError) as error:
        state.update(state='closed', reason=str(error))
    except Exception as error:
        state.update(state='error', reason=str(error))
        print('\nSession stopped: ' + str(error), flush=True)
    finally:
        if process.poll() is None:
            try:
                send('exit\n')
                process.wait(timeout=2)
            except Exception:
                process.terminate()
        if state.get('state') not in ('error', 'closed'):
            state['state'] = 'closed'
        write_json(state_path, state)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--session-dir', type=Path, required=True)
    options = parser.parse_args()
    run_session(options.session_dir.resolve())
