package util;

public class GammaMath {
    public static double floatPow(double floatNum, double pow){
        return Math.signum(floatNum) * Math.pow(Math.abs(floatNum), pow);
    }
    public static double minusPlus(double floatNum, double plusNumber){
        double temp = Math.signum(floatNum) * (Math.abs(floatNum) + plusNumber);
        if (Math.signum(floatNum) != Math.signum(temp)){
            return 0;
        } else {
            return temp;
        }
    }
}