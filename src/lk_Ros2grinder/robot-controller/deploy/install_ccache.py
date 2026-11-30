"""Install ccache on robot"""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from config import CURRENT_ROBOT
import paramiko

ssh = paramiko.SSHClient()
ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
ssh.connect(CURRENT_ROBOT['host'], CURRENT_ROBOT['port'], CURRENT_ROBOT['user'], CURRENT_ROBOT['password'])

def exec_cmd(cmd, timeout=60):
    i, o, e = ssh.exec_command(cmd, timeout=timeout)
    return o.read().decode().strip() + '\n[STDERR] ' + e.read().decode().strip()

def sudo(cmd, timeout=300):
    i, o, e = ssh.exec_command(f"sudo -S {cmd}", timeout=timeout, get_pty=True)
    i.write(CURRENT_ROBOT['password'] + "\n")
    i.flush()
    i.channel.shutdown_write()
    return o.read().decode().strip() + '\n[STDERR] ' + e.read().decode().strip()

print('1. Installing ccache...')
print(sudo('apt-get update -qq && apt-get install -y -qq ccache 2>&1'))
print()

print('2. Verifying ccache...')
print(exec_cmd('which ccache && ccache --version | head -1'))
print()

print('3. ccache stats (before any use):')
print(exec_cmd('ccache -s 2>&1 | head -10'))
print()

ssh.close()
print('DONE')
