#!/usr/bin/env python3
"""Write the calibration chessboard as a US Letter landscape PDF (vector, exact mm).

    python3 make_chessboard.py [out.pdf]
"""
import sys

MM = 72.0 / 25.4
W, H = 279.4, 215.9             # letter landscape, mm
NX, NY, S = 9, 6, 27.0          # squares (8x5 inner corners) and size, mm


def main(path):
    x0, y0 = (W - NX * S) / 2, (H - NY * S) / 2
    ops = ['0 g']
    for j in range(NY):
        for i in range(NX):
            if (i + j) % 2 == 0:
                ops.append(f'{(x0 + i * S) * MM:.4f} {(y0 + j * S) * MM:.4f} '
                           f'{S * MM:.4f} {S * MM:.4f} re f')
    text = (f'Alfie stereo calibration. Print at 100% / Actual size. Pattern must measure '
            f'{NX * S:.0f} x {NY * S:.0f} mm, outer edge to outer edge.')
    ops.append(f'BT /F1 8 Tf {x0 * MM:.2f} {9 * MM:.2f} Td ({text}) Tj ET')
    stream = '\n'.join(ops).encode()
    objs = [b'<< /Type /Catalog /Pages 2 0 R /ViewerPreferences << /PrintScaling /None >> >>',
            b'<< /Type /Pages /Kids [3 0 R] /Count 1 >>',
            f'<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {W * MM:.2f} {H * MM:.2f}] /Contents '
            '4 0 R /Resources << /Font << /F1 5 0 R >> >> >>'.encode(),
            b'<< /Length %d >>\nstream\n' % len(stream) + stream + b'\nendstream',
            b'<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>']
    out, offs = b'%PDF-1.4\n', []
    for n, o in enumerate(objs, 1):
        offs.append(len(out))
        out += b'%d 0 obj\n' % n + o + b'\nendobj\n'
    xref = len(out)
    out += b'xref\n0 %d\n0000000000 65535 f \n' % (len(objs) + 1)
    out += b''.join(b'%010d 00000 n \n' % o for o in offs)
    out += (b'trailer << /Size %d /Root 1 0 R >>\nstartxref\n%d\n%%%%EOF\n'
            % (len(objs) + 1, xref))
    with open(path, 'wb') as f:
        f.write(out)


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'chessboard_letter.pdf')
