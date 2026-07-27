# Keep JNI entry points: their names are looked up by the native library via
# JNI_OnLoad-style symbol matching, so R8 must not rename or strip them.
-keepclasseswithmembers class com.androidfilter.app.NativeEngine {
    native <methods>;
}
