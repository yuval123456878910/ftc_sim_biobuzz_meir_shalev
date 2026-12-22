package org.firstinspires.ftc.teamcode.arina;

public class ArenaGrid {
    // 1 x = 1 foot
    // tile length "24 x "24
    static final public float TileWidth = 24;
    static final public float TileLength = 24;
    // matrix: hives
    static final public float[] RedHiveBottom = {2,2};
    static final public float[] RedHiveTop = {2,3};
    static final public float[] BlueHiveBottom = {3,2};
    static final public float[] BlueHiveTop = {3,4};
    // matrix park
    static final public float[] RedGraden = {0,0};
    static final public float[] BlueGarden = {5,5};
    //matrix flowers: half
    static final public float[] FlowerDE = {5, 0};
    static final public float[] Flower23 = {0,2};
    static final public float[] Flower45 = {5,3};
    static final public float[] FlowerBC = {2, 5};
    // park
    static final public float[] RedPark = {0, 4};
    static final public float[] BluePark = {5,1};

    // ---------------- Grid lines ----------------
    // The field is 6 x 6 tiles, 2 ft each (12 ft x 12 ft).
    // Lines across the field: letters a..g (7 lines, a and g are walls)
    //                         numbers 1..7 (7 lines, 1 and 7 are walls)
    // Position of a line = feet from the "a" wall / the "1" wall:
    //   a=0 b=2 c=4 d=6 e=8 f=10 g=12      1=0 2=2 3=4 4=6 5=8 6=10 7=12
    // Point = {letter in feet, number in feet}
    static final public float TILE_FT = 2;
    static final public float FIELD_FT = 12;

    /** Feet from the "a" wall to the line with this letter (a..g). */
    public static float letterFt(char letter) {
        int i = Character.toLowerCase(letter) - 'a';
        if (i < 0 || i > 6) {
            throw new IllegalArgumentException("letter must be a..g: " + letter);
        }
        return i * TILE_FT;
    }

    /** Feet from the "1" wall to the line with this number (1..7). */
    public static float numberFt(int number) {
        if (number < 1 || number > 7) {
            throw new IllegalArgumentException("number must be 1..7: " + number);
        }
        return (number - 1) * TILE_FT;
    }

    /** A grid point like "f2" -> {letter feet, number feet}. */
    public static float[] point(String name) {
        return new float[] {letterFt(name.charAt(0)), numberFt(name.charAt(1) - '0')};
    }

    /** Middle of a tile from the matrix above ({letter tile, number tile}), in feet. */
    public static float[] tileCenter(float[] tile) {
        return new float[] {tile[0] * TILE_FT + TILE_FT / 2, tile[1] * TILE_FT + TILE_FT / 2};
    }

    // ---------------- Hives (obstacle) ----------------
    // The two hives fill the middle of the field: lines c..e and 3..5.
    static final public float HIVES_MIN_FT = letterFt('c'), HIVES_MAX_FT = letterFt('e');

    /**
     * true if the straight line from -> to stays out of the hives, keeping marginFt of room
     * (about half the robot's width) between the line and them.
     */
    public static boolean clearOfHives(float[] from, float[] to, double marginFt) {
        double lo = HIVES_MIN_FT - marginFt, hi = HIVES_MAX_FT + marginFt;
        int steps = 100; // a point every few inches along the line
        for (int i = 0; i <= steps; i++) {
            double x = from[0] + (to[0] - from[0]) * i / steps;
            double y = from[1] + (to[1] - from[1]) * i / steps;
            if (x > lo && x < hi && y > lo && y < hi) {
                return false;
            }
        }
        return true;
    }

    // ---------------- Waypoints ----------------
    static final public float[] F2 = point("f2");
    static final public float[] F4 = point("f4");
    static final public float[] F6 = point("f6");
    static final public float[] B2 = point("b2");
    static final public float[] B4 = point("b4");
    static final public float[] B6 = point("b6");
    static final public float[][] WAYPOINTS = {F2, F4, F6, B2, B4, B6};

    // ---------------- Districts ----------------
    // Name "FTHG" = From letter, To letter, from number (H), to number (G).
    // Example AC13 = between lines a..c and lines 1..3.
    public static class District {
        public final String name;
        public final float minLetterFt, maxLetterFt, minNumberFt, maxNumberFt;

        District(String name) {
            this.name = name;
            minLetterFt = letterFt(name.charAt(0));
            maxLetterFt = letterFt(name.charAt(1));
            minNumberFt = numberFt(name.charAt(2) - '0');
            maxNumberFt = numberFt(name.charAt(3) - '0');
        }

        /** true if the point (letter feet, number feet) is inside this district (edges count). */
        public boolean contains(float letterFt, float numberFt) {
            return letterFt >= minLetterFt && letterFt <= maxLetterFt
                && numberFt >= minNumberFt && numberFt <= maxNumberFt;
        }
    }

    static final public District AC13 = new District("AC13");
    static final public District DG13 = new District("DG13");
    static final public District AB35 = new District("AB35");
    static final public District EG35 = new District("EG35");
    static final public District DG57 = new District("DG57");
    static final public District AC57 = new District("AC57"); // you wrote "AL57" - L is not a line, assumed AC57
    static final public District[] DISTRICTS = {AC13, DG13, AB35, EG35, DG57, AC57};

    /** The district that contains this point, or null (for example the middle c..e / 3..5). */
    public static District districtOf(float letterFt, float numberFt) {
        for (District d : DISTRICTS) {
            if (d.contains(letterFt, numberFt)) {
                return d;
            }
        }
        return null;
    }
}
