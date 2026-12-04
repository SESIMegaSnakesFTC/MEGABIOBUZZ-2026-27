package org.firstinspires.ftc.teamcode.energy;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import java.io.*;
import java.nio.charset.StandardCharsets;
import java.util.*;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.TimeUnit;

/** Diagnostico: uma leitura ADC por chamada, sem acesso ao hardware na thread de arquivo.
 * Amostras nao sao simultaneas; nao mede todos os transientes eletricos.
 */
public final class PowerRecorder implements AutoCloseable {
    public static double SAMPLE_SLOT_MS = 10;
    public static double MOTOR_ALERT_AMPS = 6, HUB_ALERT_AMPS = 18, LOW_VOLTS = 11;
    public static double CURRENT_STEP_AMPS = 2, VOLTAGE_DROP_VOLTS = 0.7;
    public static final long MAX_FILE_BYTES = 25L * 1024 * 1024;
    public interface Source {
        String name(); String type(); String connection();
        double read(); double power();
    }
    private final List<Source> sources;
    private final double[] previous, minimum, maximum;
    private final long[] lastRead;
    private final ArrayBlockingQueue<String> queue = new ArrayBlockingQueue<>(1024);
    private final Thread writer;
    private final long began = System.nanoTime();
    private volatile boolean closing, failed;
    private volatile String status = "Abrindo arquivo";
    public final String filePath;
    public long samples, dropped, events;
    public double lastReadMs, maxReadMs, channelIntervalMs;
    private long nextSample;
    private int cursor;
    private double lastLed = Double.NaN;

    public PowerRecorder(HardwareMap hw, String opMode) {
        this(new File("/sdcard/FIRST/AltaVoltagem/power"), opMode, hardwareSources(hw));
    }
    // Construtor tambem permite testar leitura/gravação sem um Hub fisico.
    public PowerRecorder(File directory, String label, List<Source> channels) {
        sources = new ArrayList<>(channels);
        previous = new double[sources.size()]; Arrays.fill(previous, Double.NaN);
        minimum = new double[sources.size()]; Arrays.fill(minimum, Double.NaN);
        maximum = new double[sources.size()]; Arrays.fill(maximum, Double.NaN);
        lastRead = new long[sources.size()];
        filePath = new File(directory, label.replaceAll("[^A-Za-z0-9_-]", "_") + "-"
                + System.currentTimeMillis() + "-" + UUID.randomUUID().toString().substring(0,8) + ".csv").getPath();
        writer = new Thread(() -> writeFile(directory), "PowerRecorder-file");
        writer.setDaemon(true); writer.start();
    }
    private static List<Source> hardwareSources(HardwareMap hw) {
        List<Source> list = new ArrayList<>();
        Set<DcMotorEx> seen = Collections.newSetFromMap(new IdentityHashMap<DcMotorEx,Boolean>());
        for (DcMotorEx motor : hw.getAll(DcMotorEx.class)) {
            if (!seen.add(motor)) continue;
            final String name = names(hw.getNamesOf(motor));
            final String connection = motor.getConnectionInfo();
            list.add(new Source() {
                public String name(){return name;} public String type(){return "MOTOR_A";}
                public String connection(){return connection;}
                public double read(){return motor.getCurrent(CurrentUnit.AMPS);}
                public double power(){return motor.getPower();}
            });
        }
        for (LynxModule hub : hw.getAll(LynxModule.class)) {
            final String name = names(hw.getNamesOf(hub));
            final String connection = hub.getSerialNumber()+" module="+hub.getModuleAddress();
            for (boolean voltage : new boolean[]{true,false}) list.add(new Source() {
                public String name(){return name;} public String type(){return voltage ? "HUB_V" : "HUB_A";}
                public String connection(){return connection;}
                public double read(){return voltage ? hub.getInputVoltage(VoltageUnit.VOLTS) : hub.getCurrent(CurrentUnit.AMPS);}
                public double power(){return Double.NaN;}
            });
        }
        return list;
    }
    private static String names(Set<String> names) {
        List<String> sorted = new ArrayList<>(names); Collections.sort(sorted); return String.join("|",sorted);
    }
    public String status(){return status;}
    public int channels(){return sources.size();}
    public static String eventFor(String type, double value, double old) {
        if (!Double.isFinite(value) || value < 0) return "INVALID";
        if ("HUB_V".equals(type)) {
            if (value < LOW_VOLTS) return "LOW_VOLTAGE";
            if (Double.isFinite(old) && old-value >= VOLTAGE_DROP_VOLTS) return "VOLTAGE_DROP";
        } else {
            if (value >= ("HUB_A".equals(type) ? HUB_ALERT_AMPS : MOTOR_ALERT_AMPS)) return "HIGH_CURRENT";
            if (Double.isFinite(old) && value-old >= CURRENT_STEP_AMPS) return "CURRENT_RISE";
        }
        return "";
    }
    public void sample(String context) {
        long now = System.nanoTime();
        if (closing || sources.isEmpty() || now < nextSample) return;
        double slot = Double.isFinite(SAMPLE_SLOT_MS) ? Math.max(5,SAMPLE_SLOT_MS) : 10;
        nextSample = now + (long)(slot*1e6);
        int index = cursor; cursor = (cursor+1)%sources.size();
        Source source = sources.get(index);
        double value = Double.NaN, power = Double.NaN;
        String error = "";
        try { value=source.read(); power=source.power(); }
        catch (RuntimeException e) { error=e.getClass().getSimpleName()+": "+e.getMessage(); }
        long ended=System.nanoTime();
        lastReadMs=(ended-now)/1e6; maxReadMs=Math.max(maxReadMs,lastReadMs);
        channelIntervalMs=lastRead[index]==0 ? Double.NaN : (now-lastRead[index])/1e6;
        lastRead[index]=now;
        String event = error.isEmpty() ? eventFor(source.type(),value,previous[index]) : "READ_ERROR";
        if (!event.isEmpty()) events++;
        if (!error.isEmpty() || !Double.isFinite(value) || value < 0) value=Double.NaN;
        previous[index]=value;
        if (Double.isFinite(value)) {
            minimum[index]=Double.isFinite(minimum[index]) ? Math.min(minimum[index],value) : value;
            maximum[index]=Double.isFinite(maximum[index]) ? Math.max(maximum[index],value) : value;
        }
        samples++;
        offer(row(now,source.name(),source.type(),source.connection(),value,power,channelIntervalMs,lastReadMs,event,context+" "+error));
    }
    /** Exibe somente cache: nenhuma consulta adicional ao Hub. Extremos desde INIT. */
    public void addLiveTelemetry(org.firstinspires.ftc.robotcore.external.Telemetry telemetry) {
        long now=System.nanoTime();
        telemetry.addLine("ENERGIA AO VIVO | extremos desde INIT");
        for (String type : new String[]{"HUB_V", "HUB_A", "MOTOR_A"}) {
            for (int i=0;i<sources.size();i++) {
                Source source=sources.get(i);
                if (!type.equals(source.type())) continue;
                String unit="HUB_V".equals(type) ? "V" : "A";
                String label=source.name()+" ["+unit+"]";
                if (lastRead[i]==0) {telemetry.addData(label,"aguardando leitura");continue;}
                double ageMs=(now-lastRead[i])/1e6;
                if (!Double.isFinite(previous[i])) {
                    telemetry.addData(label,"leitura invalida | idade %.0f ms",ageMs);continue;
                }
                String stale=ageMs>1000 ? " | DESATUALIZADO" : "";
                if ("HUB_V".equals(type)) telemetry.addData(label,"%.2f | min %.2f | %.0f ms%s",
                        previous[i], minimum[i],ageMs,stale);
                else telemetry.addData(label,"%.2f | pico %.2f | %.0f ms%s",
                        previous[i], maximum[i],ageMs,stale);
            }
        }
    }

    public void led(double command, String context) {
        if (closing || failed || !Double.isFinite(command) || Double.compare(lastLed,command)==0) return;
        lastLed=command;
        offer(row(System.nanoTime(),"light|led","LED_PWM","command_only",command,Double.NaN,Double.NaN,0,"LED_CHANGE",context));
    }
    public void mark(String text) {
        if (!closing && !failed) offer(row(System.nanoTime(),"session","MARK","",Double.NaN,Double.NaN,Double.NaN,0,"MARK",text));
    }
    private String row(long now,String name,String type,String connection,double value,double power,double gap,double readMs,String event,String context) {
        return System.currentTimeMillis()+","+(now-began)/1e6+","+csv(name)+","+csv(type)+","+csv(connection)+","+value+","+power+","+gap+","+readMs+","+csv(event)+","+csv(context)+","+dropped;
    }
    public static String csv(String text) {return "\""+text.replace("\"","\"\"").replace('\n',' ').replace('\r',' ')+"\"";}
    private void offer(String row) {if (!failed && !queue.offer(row)) dropped++;}
    private void writeFile(File directory) {
        try {
            if (!directory.isDirectory() && !directory.mkdirs()) throw new IOException("Nao criou pasta");
            if (directory.getUsableSpace()<32L*1024*1024) throw new IOException("Pouco espaco livre");
            try (FileOutputStream stream=new FileOutputStream(filePath);
                 BufferedWriter out=new BufferedWriter(new OutputStreamWriter(stream,StandardCharsets.UTF_8))) {
                out.write("wall_ms,elapsed_ms,channel,type,connection,value,command_power,channel_interval_ms,read_ms,event,context,dropped_rows\n");
                String bootId="unknown";
                try (BufferedReader boot=new BufferedReader(new FileReader("/proc/sys/kernel/random/boot_id"))) {bootId=boot.readLine();}
                catch (IOException ignored) { }
                out.write(row(System.nanoTime(),"session","MARK","",Double.NaN,Double.NaN,Double.NaN,0,"OPEN","boot_id="+bootId+" channels="+sources.size()));out.newLine();
                out.flush();stream.getFD().sync();status="Gravando";
                long flush=System.nanoTime(), sync=flush, bytes=256;
                while (!closing || !queue.isEmpty()) {
                    String row=queue.poll(100,TimeUnit.MILLISECONDS);
                    if (row!=null) {
                        out.write(row);out.newLine();bytes+=row.getBytes(StandardCharsets.UTF_8).length+1;
                        if (bytes>=MAX_FILE_BYTES) {status="Limite de 25 MB atingido";failed=true;break;}
                    }
                    long now=System.nanoTime();
                    if (now-flush>=100_000_000L) {out.flush();flush=now;}
                    if (now-sync>=500_000_000L) {out.flush();stream.getFD().sync();sync=now;}
                }
                out.write(row(System.nanoTime(),"session","MARK","",Double.NaN,Double.NaN,Double.NaN,0,"CLOSE","rows="+samples+" dropped="+dropped));out.newLine();
                out.flush();stream.getFD().sync();
                if (!failed) status="Salvo";
            }
        } catch (Exception e) {failed=true;status="Falha log: "+e.getClass().getSimpleName()+": "+e.getMessage();}
    }
    @Override public void close() {
        closing=true;
        try {writer.join(500);} catch (InterruptedException e) {Thread.currentThread().interrupt();}
    }
}
