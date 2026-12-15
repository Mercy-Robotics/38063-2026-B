package org.firstinspires.ftc.shared.bench;

/**
 * Each kernel's run checksum (the wrapping sum of {@code call(i)} over one run), pinned so the hub and the laptop prove
 * they ran the same work. Regenerate only when a kernel changes on purpose ({@code BenchKernelsTest} prints the new
 * values); a kernel change also invalidates every stored {@code cpuFactor.hubNsPerCall}.
 */
final class Checksums {
    private Checksums() {
    }

    static final long K1 = -7905713471537637449L;
    static final long K2 = -4054034983061504970L;
    static final long K3 = -6015363512504765856L;
    static final long K4 = -7840839381584341402L;
    static final long K5 = 4068132781446962680L;
    static final long K6 = 8365894312645158732L;
    static final long K7 = 262096058900L;
    static final long K7_GRID = 2020246150L;
}
