package org.firstinspires.ftc.teamcode.Mech;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Mech.Turret.HiveTracking;

import java.util.Map;
import java.util.TreeMap;


public class ValuesToShoot {

    // Chave: distancia HORIZONTAL do eixo da turret ate a hive, pela odometria (polegadas).
    //        Consultar com hive.distanceFromTurretToHive(x, y, headingDeg).
    // Valor: {posicao do servo do hood (0..1), velocidade do shooter}
    public static final TreeMap<Double, double[]> ValoresShooting = new TreeMap<>();

    static {
        // ponto(x, y, headingDeg, hood, shooter): pose medida na quadra (lado vermelho).
        // Hood = Double.NaN enquanto nao for medido.
        ponto(62, 8, 90, Double.NaN, 1270);   // RED_DOWN
        ponto(8, 8, 90, Double.NaN, 1370);
        ponto(136, 8, 90, Double.NaN, 1470);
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


    public static double motorPower(double distance){
        return interpola(distance)[1];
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
