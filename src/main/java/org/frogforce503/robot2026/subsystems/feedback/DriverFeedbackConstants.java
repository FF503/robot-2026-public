package org.frogforce503.robot2026.subsystems.feedback;

public enum DriverFeedbackConstants {
    restMode(255,255,255,255),
    turretReset(255,0,0,255),
    lobMode(0,255,0,255),
    shootMode(0,0,255,255),
    trenchMode(255,0,0,255);

    private int red;
    private int green;
    private int blue;
    private int white;

    private DriverFeedbackConstants(int red, int green, int blue, int white){
        this.red = red;
        this.green = green;
        this.blue = blue;
        this.white = white;
    }

    public int getRed(){
        return red;
    }

    public int getGreen(){
        return green;
    }

    public int getBlue(){
        return blue;
    }

    public int getWhite(){
        return white;
    }
}
