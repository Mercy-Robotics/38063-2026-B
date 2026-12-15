package org.firstinspires.ftc.shared.fieldmath.analyze;

import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.Charset;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.Locale;
import org.firstinspires.ftc.shared.fieldmath.CardFormat;
import org.firstinspires.ftc.shared.fieldmath.CsvTable;

/** One raw file FieldLabAnalyze reads: its bare name, its SHA-256 (for {@code meta.raw}, G14), and its table. */
public final class CardRun {
    private static final Charset UTF8 = Charset.forName("UTF-8");

    public final String name;
    public final String sha256;
    public final CsvTable table;

    public CardRun(String name, String sha256, CsvTable table) {
        this.name = name;
        this.sha256 = sha256;
        this.table = table;
    }

    /** Reads a file (UTF-8) and hashes its bytes exactly as stored. */
    public static CardRun read(File f) throws IOException {
        byte[] bytes = readBytes(f);
        try {
            return new CardRun(f.getName(), sha256(bytes), CsvTable.parse(new String(bytes, UTF8)));
        } catch (IllegalArgumentException e) {
            throw new IllegalArgumentException(f.getName() + ": " + e.getMessage(), e);
        }
    }

    /** A card file from text (tests). */
    public static CardRun of(String name, String text) {
        return new CardRun(name, sha256(text.getBytes(UTF8)), CsvTable.parse(text));
    }

    /** The yyyymmdd day in a card file name {@code FL-xx_<yyyymmdd>_<run>.csv}, or "" for another name. */
    public String day() {
        String d = CardFormat.dateOf(name);
        return d == null ? "" : d;
    }

    static byte[] readBytes(File f) throws IOException {
        InputStream in = new FileInputStream(f);
        try {
            byte[] buf = new byte[(int) f.length()];
            int off = 0;
            while (off < buf.length) {
                int n = in.read(buf, off, buf.length - off);
                if (n < 0) {
                    break;
                }
                off += n;
            }
            return buf;
        } finally {
            in.close();
        }
    }

    static String sha256(byte[] bytes) {
        try {
            byte[] d = MessageDigest.getInstance("SHA-256").digest(bytes);
            StringBuilder b = new StringBuilder();
            for (byte x : d) {
                b.append(String.format(Locale.ROOT, "%02x", x & 0xff));
            }
            return b.toString();
        } catch (NoSuchAlgorithmException e) {
            throw new IllegalStateException(e);
        }
    }
}
