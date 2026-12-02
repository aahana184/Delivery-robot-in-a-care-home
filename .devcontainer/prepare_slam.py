#!/usr/bin/env python3
"""Prepare the pinned SLAM dependency in ignored build storage; never touch Git."""
import hashlib
import json
from pathlib import Path
import subprocess
import tarfile
import urllib.request

REVISION='ec8f7635dea317b531c419f798f87d90a336f32e'  # upstream 2.8.5
ARCHIVE_SHA256='c480942995404009cc833b32e10ca2538c1a322b1cda94cf2744c947271fe52a'
PATCHED_FILES=('lib/karto_sdk/include/karto_sdk/Karto.h','lib/karto_sdk/src/Mapper.cpp',
               'include/slam_toolbox/slam_toolbox_common.hpp','src/slam_toolbox_common.cpp')
PATCHES=('slam_toolbox-2.8.5-no-return-rays.patch','slam_toolbox-2.8.5-startup-evidence.patch')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def prepare(root):
    cache=root/'ros2_ws/build/_slam_toolbox_source'
    cache.mkdir(parents=True,exist_ok=True)
    archive=cache/'upstream.tar.gz'
    if not archive.exists():
        url='https://codeload.github.com/SteveMacenski/slam_toolbox/tar.gz/'+REVISION
        content=urllib.request.urlopen(url,timeout=60).read()
        if hashlib.sha256(content).hexdigest()!=ARCHIVE_SHA256:
            raise RuntimeError('SLAM source checksum mismatch; download not installed')
        archive.write_bytes(content)
    if digest(archive)!=ARCHIVE_SHA256:
        raise RuntimeError('Cached SLAM source archive changed; refusing to overwrite it')
    patches=[root/'third_party/patches'/name for name in PATCHES]
    patch_hashes={p.name:digest(p) for p in patches}
    # Keep each reviewed patch set separate from older dependency/evidence caches.
    cache=cache/('patchset-'+hashlib.sha256(json.dumps(patch_hashes,sort_keys=True).encode()).hexdigest()[:12])
    cache.mkdir(parents=True,exist_ok=True)
    source=cache/('slam_toolbox-'+REVISION)
    marker=source/'.carehome-patch.json'
    if marker.exists():
        state=json.loads(marker.read_text())
        if state['patch_sha256']!=patch_hashes or any(
                digest(source/name)!=state['files'][name] for name in PATCHED_FILES):
            raise RuntimeError('Patched SLAM cache changed; preserve/review it before rebuilding')
        return source
    if not source.exists():
        with tarfile.open(archive) as bundle:
            # Check names before extracting a checksum-verified upstream archive.
            for member in bundle.getmembers():
                target=(cache/member.name).resolve()
                if not target.is_relative_to(cache.resolve()):
                    raise RuntimeError('Unsafe path in SLAM source archive')
            bundle.extractall(cache)
    for patch in patches:
        subprocess.run(['patch','--batch','--dry-run','-p1','-i',str(patch)],cwd=source,check=True,
                       stdout=subprocess.DEVNULL)
        subprocess.run(['patch','--batch','-p1','-i',str(patch)],cwd=source,check=True,
                       stdout=subprocess.DEVNULL)
    marker.write_text(json.dumps({'revision':REVISION,'patch_sha256':patch_hashes,
                                 'files':{name:digest(source/name) for name in PATCHED_FILES}},indent=2)+'\n')
    return source


if __name__=='__main__':
    print(prepare(Path(__file__).resolve().parents[1]))
