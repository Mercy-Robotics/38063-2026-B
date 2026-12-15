package org.firstinspires.ftc.teamcode.sim.view;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * A second WPILOG reader for the sim view tests, written from the format spec (wpiutil {@code datalog.adoc}) with
 * {@link ByteBuffer} and no code shared with {@code logging/WpilogReader} or {@code WpilogWriter}, so a round trip
 * through it checks the bytes rather than one class against its own inverse. It also decodes WPILib struct entries the
 * way AdvantageScope does: from the {@code /.schema/struct:<Name>} records in the file itself (field list
 * {@code <type> <name>} separated by {@code ;}, {@code double} = 8 bytes little-endian, nested structs by name).
 */
final class IndependentWpilog {
    static final class Entry {
        final int id;
        final String name;
        final String type;
        final String metadata;
        final List<Long> times = new ArrayList<>();
        final List<byte[]> payloads = new ArrayList<>();

        Entry(int id, String name, String type, String metadata) {
            this.id = id;
            this.name = name;
            this.type = type;
            this.metadata = metadata;
        }
    }

    final int version;
    final String extraHeader;
    final Map<String, Entry> byName = new LinkedHashMap<>();
    /** Struct schema text by struct name (from the file's schema entries). */
    final Map<String, String> schemas = new HashMap<>();

    IndependentWpilog(byte[] file) {
        ByteBuffer b = ByteBuffer.wrap(file).order(ByteOrder.LITTLE_ENDIAN);
        byte[] magic = new byte[6];
        b.get(magic);
        if (!"WPILOG".equals(new String(magic, StandardCharsets.US_ASCII))) {
            throw new IllegalArgumentException("not a WPILOG");
        }
        version = b.getShort() & 0xFFFF;
        int extra = b.getInt();
        byte[] eh = new byte[extra];
        b.get(eh);
        extraHeader = new String(eh, StandardCharsets.UTF_8);
        Map<Integer, Entry> byId = new HashMap<>();
        while (b.remaining() > 0) {
            int lead = b.get() & 0xFF;
            int idLen = (lead & 0x3) + 1;
            int sizeLen = ((lead >> 2) & 0x3) + 1;
            int tsLen = ((lead >> 4) & 0x7) + 1;
            int id = (int) uint(b, idLen);
            int size = (int) uint(b, sizeLen);
            long ts = uint(b, tsLen);
            byte[] payload = new byte[size];
            b.get(payload);
            if (id == 0) {
                ByteBuffer c = ByteBuffer.wrap(payload).order(ByteOrder.LITTLE_ENDIAN);
                int kind = c.get();
                int target = c.getInt();
                if (kind == 0) {
                    Entry e = new Entry(target, str(c), str(c), str(c));
                    byId.put(target, e);
                    byName.put(e.name, e);
                }
                continue;
            }
            Entry e = byId.get(id);
            if (e == null) {
                throw new IllegalStateException("record for an entry never started: " + id);
            }
            e.times.add(ts);
            e.payloads.add(payload);
            if ("structschema".equals(e.type) && e.name.startsWith("/.schema/struct:")) {
                schemas.put(e.name.substring("/.schema/struct:".length()), new String(payload, StandardCharsets.UTF_8));
            }
        }
    }

    private static long uint(ByteBuffer b, int n) {
        long v = 0;
        for (int i = 0; i < n; i++) {
            v |= (b.get() & 0xFFL) << (8 * i);
        }
        return v;
    }

    private static String str(ByteBuffer c) {
        int n = c.getInt();
        byte[] s = new byte[n];
        c.get(s);
        return new String(s, StandardCharsets.UTF_8);
    }

    Entry entry(String name) {
        return byName.get(name);
    }

    // ------------------------------------------------------------------------------------------------ structs

    /** Bytes of one struct of {@code name}, from the file's schemas. */
    int structSize(String name) {
        if ("double".equals(name)) {
            return 8;
        }
        String schema = schemas.get(name);
        if (schema == null) {
            throw new IllegalStateException("no schema for struct " + name);
        }
        int n = 0;
        for (String field : schema.split(";")) {
            n += structSize(field.trim().split("\\s+")[0]);
        }
        return n;
    }

    /** Flattens one struct of {@code name} at {@code off} into {@code out} as "path=value" pairs. */
    void decode(String name, byte[] b, int off, String path, Map<String, Double> out) {
        if ("double".equals(name)) {
            out.put(path, ByteBuffer.wrap(b, off, 8).order(ByteOrder.LITTLE_ENDIAN).getDouble());
            return;
        }
        for (String field : schemas.get(name).split(";")) {
            String[] tn = field.trim().split("\\s+");
            decode(tn[0], b, off, path.isEmpty() ? tn[1] : path + "." + tn[1], out);
            off += structSize(tn[0]);
        }
    }

    /** Decodes every struct in a {@code struct:<Name>[]} (or single) payload. */
    List<Map<String, Double>> decodeAll(String type, byte[] payload) {
        String name = type.substring("struct:".length()).replace("[]", "");
        int size = structSize(name);
        if (payload.length % size != 0) {
            throw new IllegalStateException(type + " payload " + payload.length + " is not a multiple of " + size);
        }
        List<Map<String, Double>> out = new ArrayList<>();
        for (int off = 0; off < payload.length; off += size) {
            Map<String, Double> m = new LinkedHashMap<>();
            decode(name, payload, off, "", m);
            out.add(m);
        }
        return out;
    }

    double[] doubles(byte[] payload) {
        ByteBuffer b = ByteBuffer.wrap(payload).order(ByteOrder.LITTLE_ENDIAN);
        double[] v = new double[payload.length / 8];
        for (int i = 0; i < v.length; i++) {
            v[i] = b.getDouble();
        }
        return v;
    }
}
