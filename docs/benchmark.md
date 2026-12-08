# 計測ガイド

## 測っている時間と件数

| CSVの区分 | 内容 |
| --- | --- |
| `theoretical_uart_8n1` | 片方向の8N1計算値。1バイトに10ビット時間、1 MOVEに32バイト |
| `simulated` | 仮想UARTと模擬実行器の値。STEPの物理的な出力や運動時間を表さない |
| `measured_host` | PCの実時計で測った処理時間。codecは符号化・復号1往復の率 |
| `reported_mcu_host_elapsed` | シリアル実行時に受信器が報告した累積件数と、PCの実時計を使った処理率 |
| `not_measured` | 今回取得していない実機計測や、v1の通信で取得できない値 |

UARTの片方向理論値は115200 bpsで11,520 B/s・360 MOVE/s、460800 bpsで46,080 B/s・1,440 MOVE/s、921600 bpsで92,160 B/s・2,880 MOVE/sです。制御フレーム、応答待ち時間、モーターの速度はこの値に含まれません。全二重の往路と復路は別に扱います。ネイティブUSB CDCにはこのbaud式を適用しません。 [ArduinoのSerial.begin](https://docs.arduino.cc/language-reference/en/functions/communication/serial/begin/)

## PC上で再現する

```text
motor-stream generate --output results/moves-1000.csv --count 1000
motor-stream validate --input results/moves-1000.csv
motor-stream simulate --input results/moves-1000.csv --capacity 32 --window 1 --baud 115200 --consume-us 1000 --report results/window-1.csv
motor-stream simulate --input results/moves-1000.csv --capacity 32 --window 32 --baud 115200 --consume-us 1000 --report results/window-32.csv
motor-stream simulate --input results/moves-1000.csv --capacity 16 --window 16 --baud 460800 --consume-us 0 --report results/rx-model.csv
motor-stream simulate --input results/moves-1000.csv --capacity 64 --window 64 --baud 921600 --consume-us 10000 --report results/slow-consumer.csv
motor-stream generate --output results/moves-million.csv --count 1000000
motor-stream validate --input results/moves-million.csv
motor-stream simulate --input results/moves-million.csv --capacity 4 --window 4 --baud 921600 --consume-us 0 --notice-us 500 --report results/million.csv
motor-stream benchmark --mode codec --count 1000000 --report results/codec.csv
```

`generate --pattern long` でステップ数が多い入力を作れます。模擬実行時間はステップ数によらず `--consume-us` で決まります。0は消費器に追加の時間を課さない設定で、実行にはシミュレーターの次のpollが必要です。仮想時計の刻みは既定100µs。UARTのモデルと状態通知は、この刻みとread/writeの分割設定に依存します。

破損・欠落・挿入・重複は `--fault corrupt|drop|insert|duplicate` と `--fault-frame N` でN番目のMOVEを対象にします。`stale` は指定した番目のSTATUSに古い通知を追加し、`drop-status` はそのSTATUSを落とします。ARM応答を残して累積通知の回復を確認するには `--fault drop-status --fault-frame 2` を使います。片方向の遅延は `--delay-us` と `--return-delay-us`、途絶・受信器再起動・利用者中断はそれぞれ `--cut-us`、`--reset-us`、`--abort-us` で仮想時刻を指定します。

`--trace` は開始・完了・中断と、命令番号、入力値、論理位置を逐次書き込みます。`host_exit_model_us` は接続開始からホストが結果を確定した仮想時刻、`receiver_observed_model_us` は受信器を観測した最後の仮想時刻です。途絶時はホストが停止を確認できない場合があり、ホストが終了した後も仮想受信器を観測します。

`window_wait_us` はPC側で枠が埋まっていた時間、`queue_high_water` は受信器で保持した最大件数、`max_outstanding` は書き始める前に予約した分を含むPC側の最大未完了件数です。`idle_count` と `idle_us` は最後の正常完了でキューが空になってから、次のMOVEを受理したときに確定します。初回MOVEまでの時間、最後の終了待ち、中断で閉じた待ちは含めません。完了・破棄の件数と、CRC・順序・満杯・通信期限等のエラー回数も記録します。

## 実行例

Windows x64、Clang 22.1.8（LLVM-MinGW 20260616）、CMake Release。表は上のコマンドで得た仮想結果で、実機の性能値ではありません。各ケースで入力件数と正常完了件数が一致しました。

| 命令数 | baud | 容量 / 窓 | 模擬消費 µs/件 | 仮想経過秒 | 完了件/s | 最大保持 / 最大未完了 |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 1,000 | 115200 | 32 / 1 | 1000 | 20.0512 | 49.87 | 1 / 1 |
| 1,000 | 115200 | 32 / 32 | 1000 | 2.8512 | 350.73 | 1 / 25 |
| 1,000 | 460800 | 16 / 16 | 0 | 1.2828 | 779.55 | 1 / 16 |
| 1,000 | 921600 | 64 / 64 | 10000 | 10.0416 | 99.59 | 63 / 64 |
| 1,000,000 | 921600 | 4 / 4 | 0 | 350.6172 | 2852.11 | 1 / 4 |

窓1では完了通知を待つ時間が長く、同じbaudの窓32ではMOVEの送信を並行できます。消費10msの例では、仮想UARTを速くしてもキューが蓄積し、完了率は模擬消費率に近づきました。別の異常デモで2番目のMOVEにCRC破損を入れると、受理1件・完了0件・破棄1件でFAULT_STOPPEDを確認しました。

codecをPC上で100万往復ずつ3回実行し、経過時間は429.692ms、401.675ms、369.143msでした。ホストのCPU、負荷、ビルド条件によって変わる参考値です。模擬実験の仮想時間やMCUの性能には換算しません。

Windowsでは、LLVM-MinGWとNinjaをPATHに入れ、以下の構成でビルドとCTestを再現できます。静的リンクの指定は、この環境でC++ランタイムDLLを見つけられなかったためです。

```text
cmake -S . -B build-win -G Ninja -DCMAKE_CXX_COMPILER=clang++ -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXE_LINKER_FLAGS=-static
cmake --build build-win
ctest --test-dir build-win --output-on-failure
.\build-win\motor-stream.exe validate --input examples/moves.csv
```

GCCまたはGNU形式のClangでAddressSanitizerとUndefinedBehaviorSanitizerを使う場合は、別のビルドディレクトリに `-DMOTOR_STREAM_SANITIZERS=ON` を指定します。WindowsのLLVM-MinGWではC++ランタイムとASanのDLLを実行ファイルと同じフォルダに置く方法でも検証できます。`ctest --test-dir build-sanitized --output-on-failure -LE long` で通常規模の3件を実行できます。

## 実機の計測項目

将来の実機評価では、モーター出力を無効にした受信計測と、駆動と通信を並行させる計測を行います。ボード、ライブラリ版、通信方式（UART・USB-UART・USB CDC）、baud設定、通知間隔を記録してください。受信器の `metrics()` からキュー最大使用量、ループ間隔、受信処理時間、破棄・重複・エラー件数を取得できます。v1の制御フレームにこれらを追加せず、デバッガなど別経路から取得します。ドライバやUSBバッファのオーバーランが観測できない場合は取得不可と記録してください。STEPパルスの幅や周期は、外部計測器で観測する項目です。

今回の仕様との差分として、正常終了後の明示RESETに加え、停止後の復旧用に `reset` CLIを加えました。また、異常時のホスト確定と受信器側の停止観測を区別するため、模擬結果に2つの仮想時刻を記録しています。
