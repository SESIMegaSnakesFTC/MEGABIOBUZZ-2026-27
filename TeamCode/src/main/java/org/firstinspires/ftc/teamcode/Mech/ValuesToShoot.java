package org.firstinspires.ftc.teamcode.Mech;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Mech.Turret.HiveTracking;
import org.firstinspires.ftc.teamcode.Mech.Turret.HiveTracking.Alliance;

import java.util.Map;
import java.util.TreeMap;


public class ValuesToShoot {

    // Chave: distancia HORIZONTAL do eixo da turret ate a hive DA ALIANCA, pela odometria (polegadas).
    //        Consultar com hive.distanceFromTurretToHive(x, y, headingDeg).
    // Valor: {posicao do servo do hood (0..1), velocidade do shooter}
    // Uma tabela por alianca: cada hive tem sua distancia e seus pontos medidos.
    public static final TreeMap<Double, double[]> ValoresRED  = new TreeMap<>();
    public static final TreeMap<Double, double[]> ValoresBLUE = new TreeMap<>();

    static {
        // ponto(alianca, x, y, headingDeg, hood, shooter): pose medida na quadra.
        // Hood = Double.NaN enquanto nao for medido.
        // Tuning 10/12: 1695 ticks/s (~3630 RPM) em RED_DOWN. Pontos antigos (1270/1370/1470) eram do shooter antigo.

                    //====== RED ======

        ponto(Alliance.RED, 9.7, 8.48, 90, Double.NaN, 1200);//CORNER ESQUERDO
        ponto(Alliance.RED, 62, 8, 90, Double.NaN, 1200);// RED_DOWN (tuning 11/12)
        ponto(Alliance.RED, 62, 136, -90, Double.NaN, 1200); //RED_UP
        ponto(Alliance.RED, 144-9.7, 8.48, -90, Double.NaN, 1200);//RED_RIGHT_CORNER

                    //====== BLUE ======
        ponto(Alliance.BLUE, 83, 8, 90, Double.NaN, 1200); //BLUE DOWN
        ponto(Alliance.BLUE, 9.7, 8.48, 90, Double.NaN, 1200); //CORNER ESQUERDO
        ponto(Alliance.BLUE, 144-9.7, 8.48, -90, Double.NaN, 1200); //CORNER DIREITO
        ponto(Alliance.BLUE, 83, 136, -90, Double.NaN, 1200); //BLUE_UP

    }

    // Compensador leve fora dos pontos medidos: angulo do hood fixo -> velocidade ~ raiz(distancia).
    // Limitado a +-MAX_COMP para nao exagerar longe do ponto medido.
    public static double DIST_EXP = 0.5;
    public static double MAX_COMP = 0.10;

    private static double[] compensa(double[] v, double distance, double distMedida){
        if (distMedida <= 0 || distance <= 0) return v;
        double k = Math.pow(distance / distMedida, DIST_EXP);
        k = Math.max(1 - MAX_COMP, Math.min(1 + MAX_COMP, k));
        return new double[]{v[0], v[1] * k};
    }

    private static TreeMap<Double, double[]> tabela(Alliance alliance){
        return alliance == Alliance.BLUE ? ValoresBLUE : ValoresRED;
    }

    /** Ponto medido na quadra: a distancia sai da mesma conta usada na partida (hive da alianca). */
    public static void ponto(Alliance alliance, double x, double y, double headingDeg, double hoodPos, double shooterVel){
        HiveTracking h = new HiveTracking(new Pose(x, y, Math.toRadians(headingDeg)), alliance);
        dist(alliance, h.distanceFromTurretToHive(x, y, headingDeg), hoodPos, shooterVel);
    }

    public static void dist(Alliance alliance, double distance, double ServoPosition, double MotorPower){
        tabela(alliance).put(distance, new double[]{ServoPosition, MotorPower});
    }


    public static double servoPosition(double distance, Alliance alliance){
        return interpola(distance, alliance)[0];
    }


    public static double motorPower(double distance, Alliance alliance){
        return interpola(distance, alliance)[1];
    }

    private static double[] interpola(double distance, Alliance alliance){
        TreeMap<Double, double[]> t0 = tabela(alliance);
        Map.Entry<Double, double[]> baixo = t0.floorEntry(distance);
        Map.Entry<Double, double[]> cima  = t0.ceilingEntry(distance);

        // Fora da tabela: ponto mais proximo + compensador leve pela distancia
        if (baixo == null) return compensa(cima.getValue(), distance, cima.getKey());
        if (cima == null)  return compensa(baixo.getValue(), distance, baixo.getKey());
        if (baixo.getKey().equals(cima.getKey())) return baixo.getValue();


        double t = (distance - baixo.getKey()) / (cima.getKey() - baixo.getKey());
        double[] a = baixo.getValue(), b = cima.getValue();
        return new double[]{
                a[0] + t * (b[0] - a[0]),
                a[1] + t * (b[1] - a[1])
        };
    }
}
