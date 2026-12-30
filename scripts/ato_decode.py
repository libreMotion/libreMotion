"""Undo the sparse XOR scramble of Mammotion ATO firmware images. argv: in.ota out.bin
Layout: 0x1c-byte header (magic ATO, 1 byte, u32, name[20]); body in 32-byte blocks from 0x1c.
Applies to every OTA file (ATO, CVQH, BUPG). Per full block: run of 4 bytes at block+6+4*(block[5]%6) is XORed with file[block-1 .. block+2]."""
import sys
def descramble(f, start=0x1c, blk=32):
    out = bytearray(f)
    for b in range(start, len(f) - blk + 1, blk):      # full blocks only; a trailing partial block is left as is
        t = b + 6 + 4 * (f[b + 5] % 6)
        for j in range(4): out[t + j] ^= f[b - 1 + j]
    return bytes(out)
if __name__ == "__main__":
    f = open(sys.argv[1], "rb").read(); open(sys.argv[2], "wb").write(descramble(f)[0x1c:])
