package org.firstinspires.ftc.fieldlab;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.shared.fieldmath.CardFormat;
import org.firstinspires.ftc.shared.fieldmath.CsvTable;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.Map;

/** Card files carry CardFormat's header keys and columns, under the FL-xx_yyyymmdd_run.csv name (M2-PLAN.md 3.4). */
public class CardFileTest {
    @Rule
    public TemporaryFolder tmp = new TemporaryFolder();

    private CardFile file(File dir, String card) {
        return new CardFile(dir, card, "20270103", "2027-01-03T10:00:00", 16).stamps("12.0", "abc1234").hub("CH 1.8.2");
    }

    @Test
    public void everyCardWritesItsColumnsAndTheRequiredHeader() throws Exception {
        File dir = tmp.newFolder("fieldlab");
        for (String card : CardFormat.CARDS) {
            CardFile f = file(dir, card);
            assertEquals(1, f.run());
            assertEquals(card + "_20270103_1.csv", f.name());
            if (CardFormat.FL02.equals(card)) {
                for (String k : CardFormat.FL02_EXTRA_HEADER) {
                    f.put(k, "x");
                }
            }
            f.rows().row();
            File out = f.write("all");
            CsvTable t = CsvTable.parse(new String(Files.readAllBytes(out.toPath()), StandardCharsets.UTF_8));
            assertArrayEquals(card, CardFormat.columns(card), t.columns());
            assertTrue(card, CardFormat.columnsMatch(card, t));
            assertEquals(card + " " + CardFormat.missingHeader(card, t.header()), 0,
                    CardFormat.missingHeader(card, t.header()).size());
            assertEquals(card, t.header(CardFormat.H_CARD));
            assertEquals(card + "/" + CardFile.METHOD_VERSION, t.header(CardFormat.H_METHOD));
            assertEquals("abc1234", t.header(CardFormat.H_FIELDLAB));
            assertEquals("1", t.header(CardFormat.H_RUN));
            assertEquals(1, t.rowCount());
            assertTrue(CardFormat.matches(card, out.getName()));
        }
    }

    @Test
    public void runNumbersCountUpPerCardAndDay() throws Exception {
        File dir = tmp.newFolder("runs");
        CardFile a = file(dir, CardFormat.FL01);
        assertEquals("FL-01_20270103_1.csv", a.write("cost").getName());
        assertEquals("FL-01_20270103_2.csv", a.write("cost").getName());
        CardFile b = file(dir, CardFormat.FL01);
        assertEquals(3, b.run());
        assertEquals(1, file(dir, CardFormat.FL03).run());
        CardFile other = new CardFile(dir, CardFormat.FL01, "20270104", "2027-01-04T09:00:00", 4);
        assertEquals(1, other.run());
    }

    @Test
    public void headerOrderIsTheRequiredKeysThenExtras() {
        CardFile f = file(new File(tmp.getRoot(), "none"), CardFormat.FL02);
        f.put("mainPriority", "5").put(CardFormat.H_CARD, "ignored");
        Map<String, String> h = f.header("QUIET/laptop");
        String[] keys = h.keySet().toArray(new String[0]);
        for (int i = 0; i < CardFormat.REQUIRED_HEADER.length; i++) {
            assertEquals(CardFormat.REQUIRED_HEADER[i], keys[i]);
        }
        assertEquals("mainPriority", keys[CardFormat.REQUIRED_HEADER.length]);
        assertEquals(CardFormat.FL02, h.get(CardFormat.H_CARD));
        assertEquals("QUIET/laptop", h.get(CardFormat.H_MODE));
        assertEquals("all", f.header("").get(CardFormat.H_MODE));
    }

    @Test
    public void droppedRowsAreRecorded() throws Exception {
        CardFile f = new CardFile(tmp.newFolder("full"), CardFormat.FL15, "20270103", "t", 1).stamps("s", "c");
        f.rows().row();
        f.rows().row();
        assertEquals("1", f.header("good").get("droppedRows"));
    }

    @Test
    public void saveRewritesTheSameRunWithEveryRowSoFar() throws Exception {
        File dir = tmp.newFolder("saves");
        CardFile f = file(dir, CardFormat.FL10);
        f.rows().row();
        File first = f.save("poses");
        assertEquals("FL-10_20270103_1.csv", first.getName());
        f.rows().row();
        File second = f.save("poses");
        assertEquals(first, second);
        CsvTable t = CsvTable.parse(new String(Files.readAllBytes(second.toPath()), StandardCharsets.UTF_8));
        assertEquals(2, t.rowCount());
        assertEquals("1", t.header(CardFormat.H_RUN));
        assertEquals(2, file(dir, CardFormat.FL10).run());
    }
}
