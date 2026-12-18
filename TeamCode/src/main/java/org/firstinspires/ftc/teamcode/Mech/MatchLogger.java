package org.firstinspires.ftc.teamcode.Mech;

import android.os.Environment;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;

/**
 * Grava um CSV por partida/treino para a página replay/replay.html.
 * Uso: open("tele") -> a cada loop: put(...) varias vezes + commit() -> close().
 * As colunas são as chaves do primeiro commit() mais loop_ms (período do loop, automático). Nunca lança exceção no OpMode:
 * se o arquivo falhar, o logger só desliga.
 * Arquivo: /sdcard/FIRST/logs/match_AAAAMMDD_HHMMSS_<tag>.csv
 */
public class MatchLogger {

    private static final long FLUSH_NS = 1_000_000_000L;   // descarrega no disco a cada 1 s

    private final LinkedHashMap<String, String> row = new LinkedHashMap<>();
    private final StringBuilder line = new StringBuilder(512);
    private List<String> columns = null;
    private BufferedWriter out = null;
    private long startNs, lastFlushNs, lastCommitNs;
    private String path = "";

    /** Abre o arquivo. Retorna false se não deu (o logger fica desligado). */
    public boolean open(String tag) {
        close();
        try {
            File dir = new File(Environment.getExternalStorageDirectory(), "FIRST/logs");
            if (!dir.exists() && !dir.mkdirs()) return false;
            String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            File file = new File(dir, "match_" + stamp + "_" + tag + ".csv");
            out = new BufferedWriter(new FileWriter(file));
            path = file.getAbsolutePath();
            columns = null;
            startNs = lastFlushNs = lastCommitNs = System.nanoTime();
            return true;
        } catch (IOException | RuntimeException e) {
            out = null;
            return false;
        }
    }

    public boolean isOpen() {
        return out != null;
    }

    public String getPath() {
        return path;
    }

    public void put(String key, double value) {
        row.put(key, number(value));
    }

    public void put(String key, boolean value) {
        row.put(key, value ? "1" : "0");
    }

    /** Texto (vírgula e quebra de linha viram ';'). */
    public void put(String key, Object value) {
        String s = String.valueOf(value);
        row.put(key, s.replace(',', ';').replace('\n', ';').replace('\r', ';'));
    }

    /** Fecha a linha do loop atual e grava. */
    public void commit() {
        if (out == null) {
            row.clear();
            return;
        }
        try {
            long now = System.nanoTime();
            put("loop_ms", (now - lastCommitNs) / 1e6);   // tempo entre dois commit() = periodo do loop
            lastCommitNs = now;
            if (columns == null) {
                columns = new ArrayList<>(row.keySet());
                line.setLength(0);
                line.append("t_ms");
                for (String c : columns) line.append(',').append(c);
                out.write(line.toString());
                out.newLine();
            }
            line.setLength(0);
            line.append(Math.round((now - startNs) / 1e6));
            for (String c : columns) {
                line.append(',');
                String v = row.get(c);
                if (v != null) line.append(v);
            }
            out.write(line.toString());
            out.newLine();
            if (now - lastFlushNs > FLUSH_NS) {
                out.flush();
                lastFlushNs = now;
            }
        } catch (IOException | RuntimeException e) {
            out = null;   // desliga sem derrubar o OpMode
        }
        row.clear();
    }

    public void close() {
        if (out == null) return;
        try {
            out.flush();
            out.close();
        } catch (IOException ignored) {
        }
        out = null;
    }

    private static String number(double v) {
        if (Double.isNaN(v) || Double.isInfinite(v)) return "NaN";
        return Double.toString(Math.round(v * 1000) / 1000.0);   // 3 casas
    }
}
