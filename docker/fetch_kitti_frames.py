#!/usr/bin/env python3
"""Fetch only the KITTI odometry velodyne scans used by Pagor's split files, without downloading the
80 GB data_odometry_velodyne.zip: the zip is stored uncompressed on KITTI's S3 bucket, so single members
are read with HTTP range requests (pip install remotezip).

  python3 fetch_kitti_frames.py <data> --seqs 06 08 [--split hard] [--downsample 1]
writes <data>/SS/velodyne/NNNNNN.bin, i.e. the layout expected next to the authors' kitti_labels.zip
(<data> = kitti_labels/dataset/sequences). --downsample N keeps every N-th pair, as kitti_bm does.
"""
import argparse
import os
import time
from concurrent.futures import ThreadPoolExecutor
from remotezip import RemoteZip

URL = 'https://s3.eu-central-1.amazonaws.com/avg-kitti/data_odometry_velodyne.zip'
SPLITS = {'easy': '3to5', 'medium': '8to10', 'hard': '10to15'}
HERE = os.path.dirname(os.path.abspath(__file__))

ap = argparse.ArgumentParser()
ap.add_argument('out')
ap.add_argument('--seqs', nargs='+', default=['00', '05', '06', '07', '08'])
ap.add_argument('--split', choices=sorted(SPLITS), default='hard')
ap.add_argument('--downsample', type=int, default=1)
ap.add_argument('--threads', type=int, default=8)
a = ap.parse_args()

wanted = []
for seq in a.seqs:
    path = os.path.join(HERE, '..', 'data_split', 'kitti', 'kitti%s_%s.txt' % (seq, SPLITS[a.split]))
    frames = set()
    with open(path) as f:
        for cnt, line in enumerate(f, 1):
            if a.downsample > 1 and cnt % a.downsample != 0:
                continue
            frames.update(int(v) for v in line.split()[:2])
    wanted += ['dataset/sequences/%s/velodyne/%06d.bin' % (seq, i) for i in sorted(frames)]

sizes = {i.filename: i.file_size for i in RemoteZip(URL).infolist()}


def target(name):
    return os.path.join(a.out, name[len('dataset/sequences/'):])


names = [n for n in wanted if not (os.path.isfile(target(n)) and os.path.getsize(target(n)) == sizes[n])]
print('fetching %d of %d scans' % (len(names), len(wanted)), flush=True)


def get(chunk):
    done = 0
    for _ in range(10):  # S3 occasionally resets connections: reopen and continue
        try:
            with RemoteZip(URL) as z:
                for n in chunk[done:]:
                    os.makedirs(os.path.dirname(target(n)), exist_ok=True)
                    with z.open(n) as src, open(target(n), 'wb') as dst:
                        dst.write(src.read())
                    done += 1
            return done
        except Exception as e:  # noqa: BLE001 - retry on any network error
            print('retry after error: %s' % e, flush=True)
            time.sleep(5)
    raise RuntimeError('too many errors')


with ThreadPoolExecutor(a.threads) as ex:
    print('done: %d scans' % sum(ex.map(get, [names[i::a.threads] for i in range(a.threads)])), flush=True)
