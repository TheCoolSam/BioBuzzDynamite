#!/bin/bash
# Compiles ALL of TeamCode (OpModes included) with javac and runs every test/*Scenarios suite, without Gradle.
#
# Usage: tools/run-desktop-tests.sh <deps-dir>
#   <deps-dir> holds: the classes.jar of each FTC SDK 12.0.0 aar (RobotCore, Hardware, FtcCommon, Vision, ...) in any
#   sub-folder, Pedro core-3.0.2.jar, and an android.jar (com.google.android:android:4.1.1.4 is enough).
#   All of these are on Maven Central. Pedro "revhub" / "tuning" are not, so the Pedro tuner sources and the two
#   Pedro files that need revhub are left out and tools/desktop-stubs stands in for them and for FTC Dashboard.
#   Nothing here is used by the robot build.
set -u
DEPS=${1:?usage: tools/run-desktop-tests.sh <deps-dir>}
ROOT=$(cd "$(dirname "$0")/.." && pwd)
T=$ROOT/TeamCode/src/main/java/org/firstinspires/ftc/teamcode
OUT=${OUT:-$ROOT/build/desktop-tests}
C=$OUT/classes
rm -rf "$C"; mkdir -p "$C"
JARS=$(find "$DEPS" -name "*.jar" | tr '\n' ':')
CP="$JARS"
PAT='^import (com\.pedropathing\.(ftc|revhub|tuning)|com\.bylazar|dev\.)'
cd "$T"
SRC=$(grep -L -E "$PAT" $(find . -name "*.java") | grep -v -E '/(Tuning|PedroFactory|PedroSaved)\.java$')
SRC="$SRC $(find "$ROOT/tools/desktop-stubs" -name "*.java")"
if ! javac -nowarn -encoding UTF-8 --release 8 -cp "$CP" -d "$C" $SRC > "$OUT/javac.log" 2>&1; then
    cat "$OUT/javac.log"; echo "Desktop compilation FAILED"; exit 1
fi
pass=0; fail=0
for f in "$T"/test/*Scenarios.java; do
    n=$(basename "$f" .java)
    if java -cp "$C:$CP" "org.firstinspires.ftc.teamcode.test.$n" > "$OUT/$n.log" 2>&1; then
        pass=$((pass + 1)); echo "ok   $n: $(tail -1 "$OUT/$n.log")"
    else
        fail=$((fail + 1)); echo "FAIL $n"; tail -5 "$OUT/$n.log"
    fi
done
echo "suites passed=$pass failed=$fail"
[ "$fail" -eq 0 ]
