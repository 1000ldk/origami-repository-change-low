# motor-stream

折り紙の展開図に沿って紙に折筋を付ける機械のための、モーター命令の送信・実行基盤です。PCが生成した相対移動命令を、マイコンが固定容量のキューに受け取り、前の移動が終わるたびに次の命令を実行します。PC上のシミュレーターでも、同じ符号化・送信窓・受信器を通ります。

PCとマイコンの間の取り決めを先に作ることで、機構や経路生成がまだ決まっていなくても、通信、キュー、実行のどこで待ち時間が生じるかを調べられます。今回の入力は生成済みの命令CSVです。展開図の読み込み、加工経路、機構に応じた運動の計算は上流で扱います。

## PCだけで試す

CMake 3.16以上とC++17対応コンパイラが必要です。ホストとテストはC++17、共通のcodec・受信器はC++11です。PC版の実行に外部ライブラリは要りません。

WindowsでVisual Studio 2022のC++ビルドツールを使う例です。

```powershell
cmake -S . -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
.\build\Release\motor-stream.exe validate --input examples/moves.csv
.\build\Release\motor-stream.exe simulate --input examples/moves.csv --trace results/example-trace.csv --report results/example.csv
```

Linuxのビルド手順です。

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
./build/motor-stream validate --input examples/moves.csv
./build/motor-stream simulate --input examples/moves.csv --trace results/example-trace.csv --report results/example.csv
```

サンプルでは、受理と正常完了がともに3件、論理位置は200 stepになります。ログの期待値は [examples/expected_trace.csv](examples/expected_trace.csv) です。`--help` で全コマンドとオプションを確認できます。

## 命令が実行されるまで

```text
CSVを1行ずつ読む → 32バイトのMOVE → 受信側の固定長キュー → モーターアダプター
                          ↑              │ 受理・正常完了を累積番号で通知
                          └──────────────┘ 正常完了した分だけ次を送る
```

- CSVのヘッダーは `steps,max_speed_sps,accel_sps2`。それぞれ相対ステップ数、最大速度（step/s）、加減速度（step/s²）です。1 stepはドライバのSTEP入力1パルスに対応します。
- `validate` で先に全件を確認できます。実行中にも各行を検証します。途中の不正行で中断した場合、すでに動いた分は取り消せません。ヘッダーだけのCSVは0件として完了します。
- PCはHELLO_ACKとARMEDを確認してからMOVEを送り、受信側は受理した最後の番号と正常完了した最後の番号を返します。キューの既定容量32には実行中の命令も含みます。受理だけでは送信枠は空きません。
- 最後のMOVEと同じストリームにENDを送り、FINISHEDで全件の正常完了を確認します。正常終了時は続けてRESET_SESSIONの応答を確認します。
- 異常時は未開始の命令を破棄し、実行中の命令に停止を要求します。停止した命令は完了件数に入りません。通信が回復しても自動再開しません。

## デモと計測

以下の `motor-stream` はビルドした実行ファイルのパスに置き換えてください。

```text
motor-stream generate --output results/moves-1000.csv --count 1000
motor-stream simulate --input results/moves-1000.csv --capacity 32 --window 32 --baud 115200 --consume-us 1000 --report results/sim.csv
motor-stream benchmark --mode codec --report results/codec.csv
motor-stream simulate --input examples/moves.csv --consume-us 100000 --fault corrupt --fault-frame 2 --report results/corrupt.csv
```

最後のコマンドは異常終了が期待値です。送信の分割、遅い戻り通信、破損や切断もPC上で再現できます。条件を変える手順とCSVの見方は [計測ガイド](docs/benchmark.md)、ワイヤー上の値と状態遷移は [プロトコル仕様](docs/protocol.md) を参照してください。

## Arduino接続例

参考アダプターはAccelStepper 1.66を使用します。前の命令の正常完了後に `setMaxSpeed()`、`setAcceleration()`、`move()` を1回ずつ呼び、通常ループの `run()` で駆動を進めます。完了はライブラリ上でパルス出力が終わったことを表します。軸の実位置や脱調の有無を確認する機能はありません。 [AccelStepper公式API](https://www.airspayce.com/mikem/arduino/AccelStepper/classAccelStepper.html)

`arduino_library` ターゲットが、同じ共通コードをArduino CLI用のライブラリ構成に配置します。[AccelStepper 1.66の公式ZIP](https://www.airspayce.com/mikem/arduino/AccelStepper/AccelStepper-1.66.zip) を展開し、下の `<AccelStepperのパス>` は `AccelStepper.h` があるフォルダに置き換えてください。Arduino AVR Boards 1.8.7でUno用にコンパイルできました。Unoは接続例の確認に使った対象で、採用機種は未確定です。

```text
cmake --build build --target arduino_library
arduino-cli compile --fqbn arduino:avr:uno --output-dir build/arduino/uno --library build/arduino/MotorStream --library "<AccelStepperのパス>" firmware/arduino/MotorStreamReceiver
```

アップロードする際は、対象ボードのFQBNと自身で確認したポートを指定します。まずモーター出力が無効の既定設定で受信計測を行う構成です。以下のCOM3は例です。Linuxでは確認済みの `/dev/tty…` を指定します。

```text
arduino-cli upload --fqbn arduino:avr:uno --port COM3 --input-dir build/arduino/uno firmware/arduino/MotorStreamReceiver
motor-stream send --input examples/moves.csv --port COM3 --baud 115200 --link usb-uart --mode receive-bench --report results/rx.csv
```

実機で駆動する前に、MCU、STEP/DIRドライバ、ピン、方向の極性、必要なパルス幅、速度・加速度の上限、停止距離と原点の確認方法を決めてください。[config.h](firmware/arduino/MotorStreamReceiver/config.h) にあるSTEP=9、DIR=8、3µsは設定例です。モーター実行にはファームウェアの `enable_motion = true` と、PC側の明示指定の両方が必要です。

```text
motor-stream send --input examples/moves.csv --port COM3 --baud 115200 --mode motion --execute --report results/motion.csv
```

中断後、停止を確認してから再接続する場合は、最初の `send` が表示したセッションIDを使います。RESET_SESSIONは通信状態を解除する操作で、論理位置は維持されます。通信による停止はハードウェアの非常停止の代替にはなりません。

```text
motor-stream reset --port COM3 --session <表示された旧セッションID> --baud 115200
```

## 検証範囲と上流との接続

- WindowsでCLIのビルド、CTest 4件、サンプルの実行ログ比較、100万件のCSVの生成・検証・シミュレーションを確認しました。100万件では、受信器の容量4に対して保持数は最大1、PCの未完了枠は最大4でした。Arduino Uno向けはコンパイルまでです。Linuxのビルド、物理ポートでの送受信、実機への書き込み、動作とSTEPパルスタイミングは未検証です。
- 次の上流工程は、加工経路を機構に合わせて変換し、[MotionCommand](include/motor_stream/protocol.hpp) を順に生成します。当面は同じ3列のCSVを出力すれば接続できます。C++内で直接つなぐ場合は [CommandSource](src/host/csv.hpp) の `next` で1件ずつ返し、機体の上下限と `valid` で値を検査してください。
- 各命令は停止状態から始まり、停止状態で終わります。自作制御コードに初速などの追加パラメーターがある場合は、現在の3値で同じ波形を表現できるかを確認してください。
