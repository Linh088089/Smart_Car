plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
}

android {
    namespace = "com.smartcar.controller"
    compileSdk = 35
    buildFeatures { buildConfig = true }
    sourceSets { getByName("main") { jniLibs.srcDirs("libs") } }

    defaultConfig {
        applicationId = "com.smartcar.controller"
        minSdk = 26
        targetSdk = 35
        versionCode = 1
        versionName = "0.1-debug"
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }

    buildTypes {
        debug { isDebuggable = true }
        release { isMinifyEnabled = false }
    }
}

kotlin {
    jvmToolchain(17)
}

dependencies {
    implementation("androidx.core:core-ktx:1.15.0")
    implementation("androidx.appcompat:appcompat:1.7.0")
    implementation("androidx.activity:activity-ktx:1.10.0")
    implementation("net.java.dev.jna:jna:5.18.1@aar")
    implementation("com.alphacephei:vosk-android:0.3.75@aar")
    implementation(files("libs/sherpa-onnx-2.0.3.aar"))
    testImplementation(kotlin("test"))
}
