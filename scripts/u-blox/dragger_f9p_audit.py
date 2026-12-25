#!/usr/bin/env python3
"""
Created by OpenAI GPT-6 (Codex) on 2026-12-21. This code was generated
by AI and likely has not been reviewed by a human.

Read the identity and configuration of both Dragger ZED-F9P receivers.

Stop both GPS drivers and check that /dev/ttyGPS_MAIN and /dev/ttyGPS_SEC
are available. To inspect settings left in RAM, keep the receivers powered.
Run from Dragger's ROS workspace root with fuser and udevadm installed.

    python3 src/articubot_one/scripts/u-blox/dragger_f9p_audit.py | tee ~/dragger_f9p_audit.txt

The audit sends only UBX polls. Expect each receiver's USB identity, firmware,
chip ID and configuration rows for RAM, BBR and FLASH. Each row lists the key,
raw bytes and unsigned value. A STOP line gives the number of keys read before
a rejected request or timeout. A NAK can occur after the last available key.
"""

import os, sys, struct, time, termios, tty, select, fcntl, subprocess, glob

def checksum(data):
    a = b = 0
    for x in data:
        a = (a+x) & 255
        b = (b+a) & 255
    return bytes([a,b])

def poll(fd, msg, payload=b''):
    packet = msg + struct.pack('<H',len(payload)) + payload
    request = b'\xb5\x62'+packet+checksum(packet)
    if os.write(fd,request)!=len(request):
        raise IOError('short write')
    end = time.monotonic()+4
    buf = b''
    while time.monotonic()<end:
        if not select.select([fd],[],[],0.25)[0]:
            continue
        data=os.read(fd,8192)
        if not data:
            raise IOError('USB disconnected')
        buf+=data
        while True:
            i=buf.find(b'\xb5\x62')
            if i<0:
                buf=buf[-1:]
                break
            buf=buf[i:]
            if len(buf)<6: break
            n=8+int.from_bytes(buf[4:6],'little')
            if len(buf)<n: break
            if checksum(buf[2:n-2])!=buf[n-2:n]:
                buf=buf[1:]
                continue
            kind,body,buf=buf[2:4],buf[6:n-2],buf[n:]
            if kind==msg: return body
            if kind==b'\x05\x00' and body==msg: raise ValueError('NAK')
    raise TimeoutError('No UBX reply')

def audit(fd):
    v=poll(fd,b'\x0a\x04')
    for field in [v[:30],v[30:40]]+[v[i:i+30] for i in range(40,len(v),30)]:
        print(field.split(b'\0')[0].decode('ascii','replace'))
    try: print('SEC-UNIQID',poll(fd,b'\x27\x03')[4:].hex())
    except (TimeoutError,ValueError) as e: print('SEC-UNIQID',e)
    for layer,label in enumerate(['RAM','BBR','FLASH']):
        pos=0
        try:
            while True:
                header=struct.pack('<BBH',0,layer,pos)
                p=poll(fd,b'\x06\x8b',header+b'\xff\xff\xff\x0f')
                if p[:4]!=b'\x01'+header[1:]: raise ValueError('unexpected page')
                i=4
                while i<len(p):
                    k=struct.unpack_from('<I',p,i)[0]
                    i+=4
                    size={1:1,2:1,3:2,4:4,5:8}[k>>28]
                    value=p[i:i+size]
                    if len(value)!=size: raise ValueError('truncated value')
                    print(label, f'0x{k:08x}',value.hex(),int.from_bytes(value,'little'))
                    i+=size
                    pos+=1
                if i==4: break
            print(label,'END',pos)
        except (TimeoutError,ValueError) as e:
            print(label,'STOP at',pos,e)

def run():
    paths=['/dev/ttyGPS_MAIN','/dev/ttyGPS_SEC']
    if os.path.samefile(*paths): sys.exit('Aliases point to same device')
    for path in paths:
        print('===',path,os.path.realpath(path),flush=True)
        info=subprocess.check_output(['udevadm','info','-q','property','-n',path],text=True)
        for line in info.splitlines():
            if line.startswith(('ID_SERIAL','ID_PATH=','ID_VENDOR_ID','ID_MODEL_ID')): print(line)
        if subprocess.run(['fuser',path]).returncode!=1:
            sys.exit('Device busy or fuser failed')
        fd=os.open(path,os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
        try:
            fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
            old=termios.tcgetattr(fd)
            try:
                tty.setraw(fd,termios.TCSANOW)
                audit(fd)
            finally: termios.tcsetattr(fd,termios.TCSANOW,old)
        finally: os.close(fd)
if __name__=='__main__': run()

