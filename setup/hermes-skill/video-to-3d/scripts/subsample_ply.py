#!/usr/bin/env python3
"""Subsample a 3DGS PLY. Usage: subsample_ply.py in.ply out.ply N
   N = int        keep every Nth vertex
   N = T:<count>  keep an evenly spaced <count> vertices (exact size target)
Verified on-host: N-mode kept 1413983/4241948 and 312021/4368282;
T:1250000 kept exactly 1250000/4622422 and 1250000/4784816."""
import sys, os, re

def main(src, dst, n):
    # n may be an int (keep every nth) or "T:<target_count>" (even spacing)
    target = None
    if isinstance(n, str) and n.startswith('T:'):
        target = int(n[2:])
    with open(src, 'rb') as f:
        head = f.read(1 << 16)
        end = head.index(b'end_header\n') + len(b'end_header\n')
        hdr = head[:end].decode()
        vc = int(re.search(r'element vertex (\d+)', hdr).group(1))
        props = [l.split() for l in hdr.split('\n') if l.startswith('property ')]
        SZ = {'float': 4, 'double': 8, 'int': 4, 'uint': 4, 'short': 2,
              'ushort': 2, 'uchar': 1}
        row = sum(SZ[p[1]] for p in props)
        if target is not None:
            target = min(target, vc)
            keep_idx = ([round(i * (vc - 1) / (target - 1)) for i in range(target)]
                        if target > 1 else [0])
        else:
            keep_idx = list(range(0, vc, n))
        new_vc = len(keep_idx)
        new_hdr = hdr.replace(f'element vertex {vc}', f'element vertex {new_vc}')
        with open(dst, 'wb') as g:
            g.write(new_hdr.encode())
            CH = 1 << 22
            out = bytearray()
            done = 0
            while done < new_vc:
                # read enough input rows to cover the next `need` kept rows
                need = min(CH // row + 1, new_vc - done)
                span = keep_idx[done + need - 1] - keep_idx[done] + 1
                f.seek(end + keep_idx[done] * row)
                data = f.read(span * row)
                for k in range(need):
                    base = (keep_idx[done + k] - keep_idx[done]) * row
                    out += data[base:base + row]
                if len(out) > (1 << 24):
                    g.write(out); out = bytearray()
                done += need
            g.write(out)
    print(f'kept {new_vc}/{vc} vertices -> {dst} ({os.path.getsize(dst)/1e6:.1f} MB)')

if __name__ == '__main__':
    arg = sys.argv[3]
    main(sys.argv[1], sys.argv[2], int(arg) if arg.isdigit() else arg)
