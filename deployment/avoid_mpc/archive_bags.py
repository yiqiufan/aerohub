"""Compress closed rosbag SQLite chunks; the newest writer chunk stays untouched."""
import gzip
import hashlib
import json
from pathlib import Path
import signal
import sys
import time


def archive(source, evidence):
    before=source.stat()
    destination=source.with_suffix('.db3.gz')
    partial=destination.with_suffix('.gz.part')
    digest=hashlib.sha256()
    with source.open('rb') as original, gzip.open(partial,'wb',compresslevel=1) as compressed:
        while chunk:=original.read(4*1024*1024):
            digest.update(chunk);compressed.write(chunk)
    verified=hashlib.sha256()
    with gzip.open(partial,'rb') as compressed:
        while chunk:=compressed.read(4*1024*1024):verified.update(chunk)
    after=source.stat()
    if digest.digest()!=verified.digest() or (before.st_size,before.st_mtime_ns)!=(after.st_size,after.st_mtime_ns):
        raise RuntimeError('Closed bag changed or compression verification failed: '+str(source))
    partial.replace(destination)
    record={'path':str(source.relative_to(evidence)),'sha256':digest.hexdigest(),
            'original_bytes':before.st_size,'compressed_bytes':destination.stat().st_size}
    manifest=evidence/'lossless-compression.json'
    records=json.loads(manifest.read_text()) if manifest.exists() else []
    records=[r for r in records if r['path']!=record['path']]+[record]
    temporary=manifest.with_suffix('.json.part')
    temporary.write_text(json.dumps(records,indent=2)+'\n');temporary.replace(manifest)
    source.unlink()
    print(json.dumps(record),flush=True)


def main():
    evidence=Path(sys.argv[1]);stopping=False
    def stop(*_):
        nonlocal stopping
        stopping=True
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    while not stopping:
        for directory in ('rosbag','depthbag'):
            chunks=sorted((evidence/directory).glob('*.db3'),key=lambda p:int(p.stem.rsplit('_',1)[1]))
            for source in chunks[:-1]:
                if stopping:break
                archive(source,evidence)
        time.sleep(.25)


if __name__=='__main__':main()
