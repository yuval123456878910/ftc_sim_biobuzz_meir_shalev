package android.content.res;

/** The simulator has no app resources: every lookup returns 0 ("not found"), like Android. */
public class Resources {
    public int getIdentifier(String name, String defType, String defPackage) { return 0; }
}
