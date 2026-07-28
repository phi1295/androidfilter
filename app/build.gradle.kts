plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
    id("org.jetbrains.kotlin.plugin.parcelize")
}

android {
    namespace = "com.androidfilter.app"
    compileSdk = 34
    // NDK r27+ defaults its linker to 16 KB ELF segment alignment and ships
    // 16-KB-aligned prebuilt libraries (libc++_shared.so, from
    // ANDROID_STL=c++_shared below) -- older NDKs produce .so files that
    // fail Android 15+'s 16 KB page size compatibility check. Requires this
    // exact NDK version installed via SDK Manager > SDK Tools > NDK (Side by
    // side); bump the version string here if you install a newer one.
    ndkVersion = "27.0.12077973"

    defaultConfig {
        applicationId = "com.androidfilter.app"
        minSdk = 26
        targetSdk = 34
        versionCode = 1
        versionName = "1.0"

        externalNativeBuild {
            cmake {
                cppFlags += "-std=c++17"
                arguments += "-DANDROID_STL=c++_shared"
            }
        }
        ndk {
            abiFilters += listOf("arm64-v8a", "armeabi-v7a", "x86_64")
        }
    }

    externalNativeBuild {
        cmake {
            path = file("src/main/cpp/CMakeLists.txt")
            version = "3.22.1"
        }
    }

    buildTypes {
        release {
            isMinifyEnabled = false
            proguardFiles(getDefaultProguardFile("proguard-android-optimize.txt"), "proguard-rules.pro")
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }

    kotlinOptions {
        jvmTarget = "17"
    }

    buildFeatures {
        aidl = true
    }
}

dependencies {
    implementation("androidx.core:core-ktx:1.13.1")
    implementation("androidx.appcompat:appcompat:1.7.0")
    implementation("com.google.android.material:material:1.12.0")
    // OSMDroid: real map tiles for MapActivity's live-position test view.
    // Chosen over the Google Maps SDK to avoid an API key and the Play
    // Services dependency this project otherwise deliberately avoids (see
    // README) -- osmdroid pulls tiles straight from OpenStreetMap over
    // plain HTTP(S), no account/key needed.
    implementation("org.osmdroid:osmdroid-android:6.1.20")
}
