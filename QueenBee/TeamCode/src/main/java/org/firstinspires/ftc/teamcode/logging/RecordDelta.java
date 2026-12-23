package org.firstinspires.ftc.teamcode.logging;

/**
 * Lossless compression of a {@link LogRecord} against the same group's last written record. The payload is a kind byte, then
 * for {@link #FULL} the record as it is, or for {@link #XOR} tokens {@code (zero-run, literal-count, literal bytes)} of the
 * byte-wise XOR with a record of the same length (counts are LEB128 varints; bytes after the last token are unchanged).
 * No allocation.
 */
public final class RecordDelta {
    private RecordDelta() {
    }

    public static final int FULL = 0;
    public static final int XOR = 1;

    /** Shorter zero runs stay inside a literal: a new token costs at least two bytes. */
    static final int MIN_SKIP = 3;

    public static int maxEncoded(int n) {
        return n + 1;
    }

    /**
     * Encodes {@code cur[0, n)} into {@code out} at {@code off} and returns the bytes written (at most
     * {@link #maxEncoded}). {@code full} or a different {@code prevLen} (-1: none) forces a full record.
     */
    public static int encode(byte[] cur, int n, byte[] prev, int prevLen, boolean full, byte[] out, int off) {
        if (!full && prevLen == n) {
            int w = off + 1;
            int limit = off + n; // the delta must beat the full record
            int i = 0;
            boolean ok = true;
            while (i < n) {
                int z = i;
                while (z < n && cur[z] == prev[z]) {
                    z++;
                }
                if (z == n) {
                    break; // trailing zeros are implicit
                }
                int skip = z - i;
                int end = z;
                while (end < n) {
                    if (cur[end] != prev[end]) {
                        end++;
                        continue;
                    }
                    int run = end;
                    while (run < n && cur[run] == prev[run] && run - end < MIN_SKIP) {
                        run++;
                    }
                    if (run - end >= MIN_SKIP || run == n) {
                        break;
                    }
                    end = run;
                }
                int lit = end - z;
                if (w + varintLength(skip) + varintLength(lit) + lit > limit) {
                    ok = false;
                    break;
                }
                w = putVarint(out, w, skip);
                w = putVarint(out, w, lit);
                for (int k = z; k < end; k++) {
                    out[w++] = (byte) (cur[k] ^ prev[k]);
                }
                i = end;
            }
            if (ok) {
                out[off] = XOR;
                return w - off;
            }
        }
        out[off] = FULL;
        System.arraycopy(cur, 0, out, off + 1, n);
        return n + 1;
    }

    /**
     * Decodes {@code payload[0, len)} in place over {@code record}, the group's last decoded record. Returns the decoded
     * length, or -1 when the payload is malformed or a delta has no base.
     */
    public static int decode(byte[] payload, int len, byte[] record, int recordLen) {
        if (len < 1) {
            return -1;
        }
        int kind = payload[0];
        if (kind == FULL) {
            if (len - 1 > record.length) {
                return -1;
            }
            System.arraycopy(payload, 1, record, 0, len - 1);
            return len - 1;
        }
        if (kind != XOR || recordLen < 0) {
            return -1;
        }
        int at = 1;
        int pos = 0;
        while (at < len) {
            long skip = 0;
            int shift = 0;
            while (true) {
                if (at >= len) {
                    return -1;
                }
                int b = payload[at++] & 0xFF;
                skip |= (long) (b & 0x7F) << shift;
                shift += 7;
                if (b < 0x80) {
                    break;
                }
            }
            long lit = 0;
            shift = 0;
            while (true) {
                if (at >= len) {
                    return -1;
                }
                int b = payload[at++] & 0xFF;
                lit |= (long) (b & 0x7F) << shift;
                shift += 7;
                if (b < 0x80) {
                    break;
                }
            }
            pos += (int) skip;
            if (pos + lit > recordLen || at + lit > len) {
                return -1;
            }
            for (int k = 0; k < lit; k++) {
                record[pos++] ^= payload[at++];
            }
        }
        return recordLen;
    }

    static int varintLength(int v) {
        int n = 1;
        while (v >= 0x80) {
            v >>>= 7;
            n++;
        }
        return n;
    }

    static int putVarint(byte[] out, int at, int v) {
        while (v >= 0x80) {
            out[at++] = (byte) (v | 0x80);
            v >>>= 7;
        }
        out[at++] = (byte) v;
        return at;
    }
}
