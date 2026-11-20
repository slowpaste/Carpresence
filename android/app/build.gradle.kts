import java.util.Properties

plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
}

// Built-in relay login (android/truck-key.properties, gitignored): the truck connects on launch
// with nothing to type. Without the file the app builds as before and asks for a login.
val truckKey = Properties().apply {
    rootProject.file("truck-key.properties").takeIf { it.exists() }?.inputStream()?.use { load(it) }
}
fun keyField(name: String) = "\"" + (truckKey.getProperty(name) ?: "").replace("\"", "") + "\""

android {
    testOptions { unitTests.isReturnDefaultValues = true } // SystemClock etc. return 0 in JVM tests
    namespace = "com.teleplisence.truck"
    compileSdk = 35

    defaultConfig {
        applicationId = "com.teleplisence.truck"
        minSdk = 29
        targetSdk = 35
        versionCode = 1
        versionName = "0.1"
        buildConfigField("String", "RELAY_URL", keyField("relayUrl"))
        buildConfigField("String", "RELAY_USER", keyField("relayUser"))
        buildConfigField("String", "RELAY_TOKEN", keyField("relayToken"))
    }
    buildFeatures { buildConfig = true }

    // The cockpit, SLAM and planner are the same files the laptop server serves
    sourceSets["main"].assets.srcDirs("../../public")
    androidResources { ignoreAssetsPattern = "!.git:!*.glb.bak" }

    buildTypes {
        release { isMinifyEnabled = false; signingConfig = signingConfigs.getByName("debug") }
    }
    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }
    kotlinOptions { jvmTarget = "17" }
}

dependencies {
    val camerax = "1.4.1"
    implementation("androidx.core:core-ktx:1.13.1")
    implementation("androidx.lifecycle:lifecycle-service:2.8.7")
    implementation("androidx.camera:camera-core:$camerax")
    implementation("androidx.camera:camera-camera2:$camerax")
    implementation("androidx.camera:camera-lifecycle:$camerax")
    implementation("org.nanohttpd:nanohttpd-websocket:2.3.1")
    implementation("com.squareup.okhttp3:okhttp:4.12.0") // uplink to the internet relay
    implementation("com.google.zxing:core:3.5.3")        // the "scan to drive" QR code, drawn natively
    testImplementation("junit:junit:4.13.2")
    testImplementation("org.json:json:20240303") // the real org.json (Android's is a stub in JVM tests)
}
