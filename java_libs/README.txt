Libraries your robot code uses (.jar or .aar files) go in this folder.
The easy way: File > Upload library... in the simulator. Or copy them here and press F5.

In Android Studio they are the "implementation '...'" lines of TeamCode/build.gradle. Gradle keeps the downloaded
files in your user folder: .gradle/caches/modules-2/files-2.1/<library name>/...  Copy the .jar / .aar from there,
and also the libraries it needs itself.

FTC Dashboard is already built in: don't add it.
A library that needs a real robot or an Android phone can still fail in the simulator.
