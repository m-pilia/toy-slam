plugins {
    alias(libs.plugins.android.application)
    alias(libs.plugins.kotlin.compose)
}

val minSdkLevel = 31
val rustJniLibsDir = layout.buildDirectory.dir("rustJniLibs")

android {
    namespace = "toyslam.spike"
    compileSdk {
        version = release(37) {
            minorApiLevel = 2
        }
    }
    // Must match the versions installed in container/Containerfile.
    buildToolsVersion = "37.0.0"
    ndkVersion = "30.0.16248370"

    defaultConfig {
        applicationId = "toyslam.spike"
        minSdk = minSdkLevel
        targetSdk = 37
        versionCode = 1
        versionName = "0.1.0"
        ndk {
            abiFilters += "arm64-v8a"
        }
    }

    signingConfigs {
        getByName("debug") {
            storeFile = rootProject.file(".keystore/debug.keystore")
            storePassword = "android"
            keyAlias = "androiddebugkey"
            keyPassword = "android"
        }
    }

    buildFeatures {
        buildConfig = true
        compose = true
    }

    sourceSets {
        getByName("main") {
            jniLibs.directories.add(rustJniLibsDir.get().asFile.path)
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_21
        targetCompatibility = JavaVersion.VERSION_21
    }
}

// Always runs: cargo itself decides what needs rebuilding.
val cargoNdkBuild = tasks.register<Exec>("cargoNdkBuild") {
    workingDir = rootProject.file("native")
    commandLine(
        "cargo", "ndk",
        "-t", "arm64-v8a",
        "-P", minSdkLevel.toString(),
        "-o", rustJniLibsDir.get().asFile.path,
        "build", "--release", "-p", "toy_slam_native",
    )
    outputs.dir(rustJniLibsDir)
    outputs.upToDateWhen { false }
}

tasks.named("preBuild") {
    dependsOn(cargoNdkBuild)
}

dependencies {
    implementation(libs.androidx.core.ktx)
    implementation(libs.androidx.activity.compose)
    implementation(libs.androidx.lifecycle.runtime.compose)
    implementation(platform(libs.compose.bom))
    implementation(libs.compose.ui)
    implementation(libs.compose.foundation)
    implementation(libs.compose.material3)
}
