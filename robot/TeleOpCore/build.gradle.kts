import org.gradle.api.tasks.Copy
import org.jetbrains.kotlin.gradle.dsl.JsModuleKind

plugins {
    kotlin("multiplatform")
}

repositories {
    mavenCentral()
}

kotlin {
    jvm {
        compilerOptions {
            jvmTarget.set(org.jetbrains.kotlin.gradle.dsl.JvmTarget.JVM_1_8)
        }
    }

    js {
        browser()
        binaries.executable()
        compilerOptions {
            moduleKind.set(JsModuleKind.MODULE_ES)
            sourceMap.set(false)
        }
    }

    sourceSets {
        commonMain {
            kotlin.srcDir("src/commonMain/kotlin")
        }
        jvmMain {
            kotlin.srcDir("src/jvmMain/kotlin")
        }
        jsMain {
            kotlin.srcDir("src/jsMain/kotlin")
        }
    }

    tasks.register<Copy>("copyBrowserBundle") {
        dependsOn("jsProductionExecutableCompileSync")
        from(layout.buildDirectory.dir("compileSync/js/main/productionExecutable/kotlin")) {
            include("*.mjs")
        }
        into(rootProject.layout.projectDirectory.dir("../../simulator/src/teleop/generated/kotlin"))
    }
}
