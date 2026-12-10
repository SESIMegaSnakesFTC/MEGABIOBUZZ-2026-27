package org.firstinspires.ftc.teamcode.Mech;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Mech.Turret.HiveTracking;

import java.util.Map;
import java.util.TreeMap;


public class ValuesToShoot {

    // Chave: distancia HORIZONTAL do eixo da turret ate a hive, pela odometria (polegadas).
    //        Consultar com hive.distanceFromTurretToHive(x, y, headingDeg).
    // Valor: {posicao do hood (ticks), velocidade do shooter}
    public static final TreeMap<Double, double[]> ValoresShooting = new TreeMap<>();

    static {
        // ponto(x, y, headingDeg, hood, shooter): pose medida na quadra (lado vermelho).
        // Hood = Double.NaN enquanto nao for usado.
        ponto(62, 8, 90, Double.NaN, 1295);   // RED_DOWN
        ponto(8, 8, 90, Double.NaN, 1440);
        ponto(136, 8, 90, Double.NaN, 1440);
    }

    /** Ponto medido na quadra: a distancia sai da mesma conta usada na partida. */
    public static void ponto(double x, double y, double headingDeg, double hoodPos, double shooterVel){
        HiveTracking h = new HiveTracking(new Pose(x, y, Math.toRadians(headingDeg)), HiveTracking.Alliance.RED);
        dist(h.distanceFromTurretToHive(x, y, headingDeg), hoodPos, shooterVel);
    }

    public static void dist(double distance, double ServoPosition, double MotorPower){
        ValoresShooting.put(distance, new double[]{ServoPosition, MotorPower});
    }


    public static double servoPosition(double distance){
        return interpola(distance)[0];
    }


    // Fora da tabela a velocidade continua seguindo a distancia (reta media de todos os pontos),
    // em vez de travar no valor da ponta. Limitada para nao pedir absurdo.
    public static double MIN_VEL = 800, MAX_VEL = 2000;

    public static double motorPower(double distance){
        if (Double.isNaN(distance) || ValoresShooting.isEmpty()) return Double.NaN;
        double lo = ValoresShooting.firstKey(), hi = ValoresShooting.lastKey();
        if (distance >= lo && distance <= hi) return interpola(distance)[1];

        double slope = slopeVel();
        double v = distance < lo
                ? ValoresShooting.firstEntry().getValue()[1] + slope * (distance - lo)
                : ValoresShooting.lastEntry().getValue()[1] + slope * (distance - hi);
        return Math.max(MIN_VEL, Math.min(MAX_VEL, v));
    }

    /** Inclinacao media (ticks/s por polegada) pelos minimos quadrados; >= 0 (mais longe = mais forte). */
    private static double slopeVel(){
        int n = 0;
        double sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (Map.Entry<Double, double[]> e : ValoresShooting.entrySet()){
            double x = e.getKey(), y = e.getValue()[1];
            if (Double.isNaN(y)) continue;
            n++; sx += x; sy += y; sxx += x * x; sxy += x * y;
        }
        double den = n * sxx - sx * sx;
        if (n < 2 || den == 0) return 0;
        return Math.max(0, (n * sxy - sx * sy) / den);
    }

    private static double[] interpola(double distance){
        Map.Entry<Double, double[]> baixo = ValoresShooting.floorEntry(distance);
        Map.Entry<Double, double[]> cima  = ValoresShooting.ceilingEntry(distance);

        // Fora da tabela: usa o ponto mais proximo (nao extrapola)
        if (baixo == null) return cima.getValue();
        if (cima == null)  return baixo.getValue();
        if (baixo.getKey().equals(cima.getKey())) return baixo.getValue();


        double t = (distance - baixo.getKey()) / (cima.getKey() - baixo.getKey());
        double[] a = baixo.getValue(), b = cima.getValue();
        return new double[]{
                a[0] + t * (b[0] - a[0]),
                a[1] + t * (b[1] - a[1])
        };
    }
}
