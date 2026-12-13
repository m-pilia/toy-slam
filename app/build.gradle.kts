plugins {
    alias(libs.plugins.android.application)
    alias(libs.plugins.kotlin.compose)
}

val minSdkLevel = 31
val rustJniLibsDir = layout.buildDirectory.dir("rustJniLibs")
// brief_k10L6.bin and brief_pattern.yml, shipped as assets.
val vinsSupportFiles = rootProject.file("native/vins/upstream/support_files")

android {
    namespace = "toyslam.slam"
    compileSdk {
        version = release(37) {
            minorApiLevel = 2
        }
    }
    // Must match the versions installed in container/Containerfile.
    buildToolsVersion = "37.0.0"
    ndkVersion = "30.0.16248370"

    defaultConfig {
        applicationId = "toyslam.slam"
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
            assets.directories.add(vinsSupportFiles.path)
        }
    }

    // Copied to filesDir as is on first run; compressing the 58 MB
    // vocabulary would only slow that down.
    androidResources {
        noCompress += listOf("bin", "yml")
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
        // libvins_core.so is built against c++_shared.
        "--link-libcxx-shared",
        "build", "--release", "-p", "toy_slam_native",
    )
    outputs.dir(rustJniLibsDir)
    outputs.upToDateWhen { false }
}

// vins_sys puts libvins_core.so next to the Rust outputs; cargo ndk only
// copies the cdylib itself.
val copyVinsCore = tasks.register<Copy>("copyVinsCore") {
    dependsOn(cargoNdkBuild)
    from(rootProject.file("native/target/aarch64-linux-android/release/libvins_core.so"))
    into(rustJniLibsDir.map { it.dir("arm64-v8a") })
}

tasks.named("preBuild") {
    dependsOn(cargoNdkBuild, copyVinsCore)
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
