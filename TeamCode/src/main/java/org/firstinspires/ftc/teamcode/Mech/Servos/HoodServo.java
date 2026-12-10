package org.firstinspires.ftc.teamcode.Mech.Servos;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;


public class HoodServo {

    // >>> Variáveis para ajuste de angulação <<<

    private final double Kp = 0.006;
    private final double Ki = 0.0001;
    private final double Kd = 0.0015;
    private double IntegralSUM = 0;
    private final double MAX_I = 0.023;
    /** Potencia maxima do servo do hood. Menor = movimento mais suave (era 1). */
    public static double MAX_POWER = 0.8;
    private double LastTime = 0;
    private double LastError = 0;


    //Initial Position

    private final double InitialPos = 100;


    //MAX Position servo to TICKS:

    private final int MaxServoTICKS = 500; //Todo: Medir depois


    // >>> SERVO <<<
    private CRServo hoodServo;




    public void init(HardwareMap hwMap){

        hoodServo = hwMap.get(CRServo.class, "hoodServo");

    }

    // >>> Suavidade / precisao <<<
    /** Quanto a potencia pode mudar por segundo (rampa). Menor = arranca e para mais suave. */
    public static double POWER_SLEW_PER_SEC = 2.0;
    /** Potencia minima para o hood se mexer (zona morta do CRServo + peso do hood).
     *  Era 0.04: fraco demais, o hood nao saia do lugar. */
    public static double KS = 0.15;
    /** Potencia positiva tem que fazer o encoder do hood SUBIR. Se nao, true.
     *  Descobrir no HoodTeste (linha "Sentido"). */
    public static boolean REVERSED = false;
    /** Para quando chega a menos disso do alvo (ticks)... */
    public static double STOP_BAND = 8;
    /** ...e so volta a corrigir se sair mais que isso (histerese: nao fica tremendo). */
    public static double RESUME_BAND = 15;

    private double lastPos = Double.NaN;
    private double velFilt = 0;     // velocidade do hood filtrada (ticks/s)
    private double lastOut = 0;
    private boolean parado = true;

    /** Forca extra de arranque aprendida (somada ao KS). Ver hoodAjust. */
    private double ksExtra = 0;
    /** Quanto a forca de arranque sobe por segundo enquanto o hood nao sai do lugar. */
    public static double KS_LEARN_PER_S = 0.4;
    /** Maximo de forca extra aprendida. */
    public static double KS_EXTRA_MAX = 0.35;
    /** Forca de arranque total aprendida (telemetria): coloque em KS para ja comecar certo. */
    public double getLearnedKS(){ return KS + ksExtra; }

    public void hoodAjust(double posTICKS, double currentPos){

        // alvo invalido (tabela sem medir): para o servo
        if (Double.isNaN(posTICKS)){
            stop();
            return;
        }

        long now = System.nanoTime();
        double dt = LastTime == 0 ? 0 : Math.min((now - LastTime)/1e9, 0.1);
        LastTime = now;

        double error = posTICKS - currentPos;

        // D na VELOCIDADE MEDIDA (filtrada), nao na derivada do erro: o encoder tem muitos
        // ticks e a derivada do erro dava picos que saturavam o servo (o "tranco").
        if (dt > 0 && !Double.isNaN(lastPos)) {
            double vel = (currentPos - lastPos) / dt;
            velFilt += 0.3 * (vel - velFilt);
        }
        lastPos = currentPos;

        // --- Diagnostico (SO AVISA, nao troca nada) ---
        // Antes trocava REVERSED sozinho, mas o PESO do hood engana: forca fraca para cima e o
        // hood descendo pela gravidade parecia "sentido invertido" -> trocava errado e o hood
        // ficava preso no batente. Agora so mostra o aviso; o sentido certo vem do HoodTeste.
        if (Math.abs(lastOut) > 0.4 && Math.abs(velFilt) > 60 && velFilt * lastOut < 0) {
            wrongDirS += dt;
            if (wrongDirS > 0.5) invertidoAuto = true;
        } else wrongDirS = 0;
        // Travado: forca alta e o encoder parado (batente, sem forca, ou encoder desconectado)
        if (Math.abs(lastOut) > 0.3 && Math.abs(velFilt) < 10) stallS += dt; else stallS = 0;

        if (parado ? Math.abs(error) < RESUME_BAND : Math.abs(error) < STOP_BAND) {
            parado = true;
            IntegralSUM = 0;      // zera na zona morta, senao o valor velho volta depois
            LastError = error;
            write(0, dt);
            return;
        }
        parado = false;

        if (dt > 0){
            IntegralSUM += error * dt;
            IntegralSUM = Clamp(MAX_I, -MAX_I, IntegralSUM);
        }
        LastError = error;

        // Forca de arranque que APRENDE: querendo andar e parado -> sobe aos poucos ate mexer;
        // andando -> desce devagar. Assim acha sozinho a forca que o hood precisa.
        if (Math.abs(velFilt) < 15) ksExtra = Math.min(KS_EXTRA_MAX, ksExtra + KS_LEARN_PER_S * dt);
        else if (Math.abs(velFilt) > 60) ksExtra = Math.max(0, ksExtra - 0.05 * dt);

        double potence = (Kp*error) + (Ki*IntegralSUM) - (Kd*velFilt)
                + (KS + ksExtra) * Math.signum(error);
        write(Clamp(MAX_POWER, -MAX_POWER, potence), dt);//filtro -> se não o servo vai voar slk
    }

    /** Potencia direta, sem PID (teste). Respeita REVERSED. */
    public void setRawPower(double p){
        hoodServo.setPower(REVERSED ? -p : p);
        lastOut = p;
    }

    /** Potencia que esta indo para o servo agora (-1..1). */
    public double getPower(){ return lastOut; }
    /** Velocidade do hood medida pelo encoder (ticks/s, filtrada). */
    public double getVelocity(){ return velFilt; }
    /** true se o hood esta girando (pelo encoder, nao so pela potencia). */
    public boolean isMoving(){ return Math.abs(velFilt) > 20; }

    /** Escreve a potencia com rampa (sem degrau). */
    private void write(double target, double dt){
        double out = target;
        if (dt > 0) {
            double step = POWER_SLEW_PER_SEC * dt;
            out = lastOut + Clamp(step, -step, target - lastOut);
        }
        // perto de zero: zera de vez (CRServo nao fica zumbindo)
        if (target == 0 && Math.abs(out) < 0.05) out = 0;
        hoodServo.setPower(REVERSED ? -out : out);
        lastOut = out;
    }

    private double wrongDirS = 0, stallS = 0;
    private boolean invertidoAuto = false;

    /** Resumo para a telemetria. */
    public String getStatus() {
        String s;
        if (stallS > 0.5) s = "TRAVADO (forca sem mexer: batente/encoder?)";
        else if (isMoving()) s = velFilt > 0 ? "GIRANDO +" : "GIRANDO -";
        else s = Math.abs(lastOut) > 0 ? "FORCANDO" : "PARADO";
        if (invertidoAuto) s += " | SENTIDO PARECE INVERTIDO: confira no HoodTeste";
        return s;
    }

    // ================= SEM ENCODER: posicao estimada pelo TEMPO de giro =================
    // 0 = hood todo ABAIXADO (batente), 1 = todo LEVANTADO.
    // No comeco ele desce ate o batente (homing) e zera; depois soma potencia x tempo.
    /** Tempo (s) que o hood leva de baixo ate em cima com potencia 1. MEDIR com cronometro e trocar. */
    public static double FULL_TRAVEL_SEC = 1.5;
    /** Potencia e tempo do homing (empurra para BAIXO ate o batente). */
    public static double HOME_POWER = 0.5, HOME_SEC = 1.2;
    /** Potencia maxima e "ganho" (potencia por fracao de erro) no modo sem encoder. */
    public static double OL_MAX_POWER = 0.7, OL_KP = 4.0;
    /** Erro aceito (fracao do curso) para parar. */
    public static double OL_TOL = 0.02;
    /** Potencia abaixo disso nao gira o servo (zona morta): nao conta na estimativa. */
    public static double OL_DEADBAND = 0.08;

    private double estPos = Double.NaN;   // NaN = ainda nao fez homing
    private double homeT = 0;
    private long olLastNs = 0;
    private String olStatus = "-";

    /** Recomeca o homing (desce ate o batente e zera). */
    public void startHome(){ estPos = Double.NaN; homeT = 0; olLastNs = 0; }

    /**
     * Leva o hood ate 'alvo' (0 = baixo, 1 = cima) SEM encoder. Chamar todo loop.
     * Potencia POSITIVA = hood SOBE (se subir ao contrario, troque REVERSED).
     */
    public void goToFraction(double alvo){
        long ns = System.nanoTime();
        double dt = olLastNs == 0 ? 0 : Math.min((ns - olLastNs) / 1e9, 0.1);
        olLastNs = ns;

        // 1) homing: desce ate o batente e zera a estimativa
        if (Double.isNaN(estPos)) {
            homeT += dt;
            hoodServo.setPower(REVERSED ? HOME_POWER : -HOME_POWER);
            lastOut = -HOME_POWER;
            olStatus = "ZERANDO (descendo ate o batente)";
            if (homeT >= HOME_SEC) { estPos = 0; hoodServo.setPower(0); lastOut = 0; }
            return;
        }
        if (Double.isNaN(alvo)) { hoodServo.setPower(0); lastOut = 0; olStatus = "SEM ALVO"; return; }
        alvo = Clamp(1, 0, alvo);

        double err = alvo - estPos;
        double p = 0;
        if (Math.abs(err) > OL_TOL) {
            p = Clamp(OL_MAX_POWER, -OL_MAX_POWER, OL_KP * err);
            if (Math.abs(p) < OL_DEADBAND + 0.07) p = Math.signum(err) * (OL_DEADBAND + 0.07);
        }
        // alvo no fundo: empurra um pouco a mais para re-zerar no batente (corrige o erro acumulado)
        if (alvo <= 0.001 && estPos <= 0.001) p = -0.15;

        hoodServo.setPower(REVERSED ? -p : p);
        lastOut = p;

        // estimativa: quanto girou = potencia util x tempo / curso
        double util = Math.max(0, Math.abs(p) - OL_DEADBAND) / (1 - OL_DEADBAND);
        estPos = Clamp(1, 0, estPos + Math.signum(p) * util * dt / FULL_TRAVEL_SEC);
        olStatus = p > 0 ? "SUBINDO" : p < 0 ? "DESCENDO" : "PARADO";
    }

    /** Posicao estimada (0 baixo .. 1 cima), NaN durante o homing. */
    public double getEstimatedFraction(){ return estPos; }
    public String getOpenLoopStatus(){ return olStatus; }

    public double Clamp(double MAX, double MIN, double value){
        return Math.min(MAX, Math.max(MIN, value));
    }


    //Talvez só precise no autônomo
    // Um passo por loop (nao trava). Retorna true quando chegou na posicao inicial
    public boolean setInitPosition(double CurrentPosition){
        if (Math.abs(InitialPos - CurrentPosition) <= 30){
            hoodServo.setPower(0);
            return true;
        }
        double pw = CurrentPosition > InitialPos ? -0.2 : 0.2;
        hoodServo.setPower(REVERSED ? -pw : pw);
        return false;
    }
    // Trava o hood onde esta: guarda a posicao na 1a chamada e corrige so se sair dela
    private double holdPos = Double.NaN;
    public void hold(double currentPos){
        if (Double.isNaN(holdPos)) holdPos = currentPos;
        hoodAjust(holdPos, currentPos);
    }

    public void stop(){
        holdPos = Double.NaN;
        hoodServo.setPower(0);
        lastOut = 0;
        LastTime = 0;
        lastPos = Double.NaN;
        velFilt = 0;
        IntegralSUM = 0;
        parado = true;
    }
}
