import serial
import struct
import sys
import time
import argparse


class LoRa():
    def __init__(self):

        self.s = serial.Serial('/dev/ttyUSB0', 9600) # シリアルポートを115200kbps, 8bit, Non parity, 1 stop-bitでオープン


    def open(self):
        self.s.open()


    def close(self):
        self.s.close()


    def readline(self, timeout = None):
        if timeout != None:
            self.s.close()
            self.s.timeout = timeout
            self.s.open()
        line = self.s.readline() # 
        # time.sleep(0.1)
        if timeout != None:
            self.s.close() # シリアルポートを閉じる
            self.s.timeout = None
            self.s.open()
        return line

    def read(self, num): # 指定されたバイト数を読み取る
        line = self.s.read(num)
        return line
    
    def read_all(self): #  全てのデータを読み取る
        line = self.s.read_all()
        return line

    def read_all_int(self):
        """LoRaからデータを読み込み、\r\nで1フレーム区切り"""
        buffer = getattr(self, "_recv_buffer", b"")  # 前回の残りを保持
        buffer += self.s.read(self.s.in_waiting or 1)

        # \r\n があるかチェック
        if b"\r\n" in buffer:
            frame, rest = buffer.split(b"\r\n", 1)
            self._recv_buffer = rest  # 残りを次回に回す
            return frame  # \r\nを除いたデータを返す

        # まだ終端が来ていなければ蓄積
        self._recv_buffer = buffer
        return None
    
    def enc_write(self, msg):
        self.s.write(msg.encode('utf-8'))


    def write(self, msg):
        self.s.write(msg)


    def make_packet(self, add, ch, payload) -> bytes: # ペイロードを作成する関数

        header = bytes([])

        t_addr = int(add) # ターゲットアドレスを取得
        t_addr_H = t_addr >> 8 # 16ビットのアドレスの上位8ビットを取得
        t_addr_L = t_addr & 0xFF # 16ビットのアドレスの下位8ビットを取得
        t_ch = int(ch) # ターゲットチャンネルを取得

        # time.sleep(0.5) # 送信間隔を0.5秒に設定

        header = bytes([t_addr_H, t_addr_L, t_ch]) # 

        # payload が bytes の場合はそのまま結合、str の場合はエンコードする
        if isinstance(payload, bytes):
            payload_bytes = payload
        else:
            payload_bytes = str(payload).encode()

        packet = header + payload_bytes + b"\r\n" # パケット(ヘッダとペイロードを結合)を作成
        return packet


    def make_packet_int(self, add, ch, payload) -> bytes: # ペイロードを作成する関数

        header = bytes([])

        t_addr = int(add) # ターゲットアドレスを取得
        t_addr_H = t_addr >> 8 # 16ビットのアドレスの上位8ビットを取得
        t_addr_L = t_addr & 0xFF # 16ビットのアドレスの下位8ビットを取得
        t_ch = int(ch) # ターゲットチャンネルを取得

        # time.sleep(0.5) # 送信間隔を0.5秒に設定

        header = bytes([t_addr_H, t_addr_L, t_ch]) # 

        packet = header + payload + b"\r\n" # パケット(ヘッダとペイロードを結合)を作成
        return packet
    

    def printable(self, l):
        # struct.unpack(フォーマット, バイナリデータ)：フォーマット指定子とパックされたバイナリデータを受け取り、アンパックされた値を含むタプル(リストのような複数の要素が並んだ値)を返す。
        # `l`の長さが文字列に変換されて、フォーマット指定子`b`が追加される。これにより入力データが符号付きバイトとして処理される。
        x = struct.unpack(str(len(l)) + 'b', l)
        y = ''  # 空文字列
        for i in range(len(x)):  # `x`タプル内の各値を反復処理。各値 x[i] について、0以上かどうかをチェック。
            if x[i] >= 0:  # 値が0以上の場合、対応するバイトが表示可能な文字を表すことを意味する。
                y = y + chr(x[i])  # chr():引数に渡した数値をコードとするUnicode文字列を返す関数。
        return y  # 文字列を返す

        # 与えられたコマンド文字列を送信し、その応答を解析するして成功か失敗かを判定する関数


    def parse(self, line): # 入力データ'line'からデータを抽出し変換する。
        # '4s4s4s'：4文字の文字列が3つ→4バイトのデータが3つ続くことを表している。各部分が4文字の文字列として解釈される。
        # 'sxx'：パディング(空白を埋めるため。'x'に意味はない。)のため
        fmt = '4s4s4s' + str(len(line) - 14) + 'sxx' # フォーマット文字列'fmt'の構築。
        data = struct.unpack(fmt, line)    # struct.unpack(フォーマット, バイナリデータ)：フォーマット指定子とパックされたバイナリデータを受け取り、アンパックされた値を含むタプル(リストのような複数の要素が並んだ値)を返す。
        hex2i = lambda x: int(x, 16) if int(x, 16) <= 0x7fff else ~ (0xffff - int(x, 16)) + 1 # lambda(ラムダ)関数'hex2i'：16進数文字列を整数に変換する役割。
        rssi = hex2i(data[0])
        panid = hex2i(data[1])
        srcid = hex2i(data[2])
        msg = data[3].decode('utf-8')
        return (rssi, panid, srcid, msg)
    
    def get_args(self):
        parser = argparse.ArgumentParser()

        parser.add_argument("serial_port")
        parser.add_argument("-b", "--baud", default="9600")
        parser.add_argument("-m", "--model", default="E220-900JP")
        parser.add_argument("--rssi", action="store_true")

        args = parser.parse_args()

        return args
    
    def receive(self):
        args = self.get_args()

        if args.model == "E220-900JP":
            print("serial port:")
            print(args.serial_port)

            print("receive waiting...")
            with serial.Serial(args.serial_port, int(args.baud), timeout=None) as ser:
                payload = bytes()
                while True:
                    if ser.in_waiting != 0:
                        payload = payload + ser.readline()
                    elif ser.in_waiting == 0 and len(payload) != 0:
                        time.sleep(0.030)
                        if ser.in_waiting == 0:
                            print(f"recv data hex dump: {payload}")
                            # hexdump.hexdump(payload)
                            if args.rssi:
                                rssi = int(payload[-1]) - 256
                                print(f"RSSI: {rssi} dBm")
                            print("RECEIVED\n")
                            payload = bytes()
        else:
            print("INVALID")
            return


    # LoRaのモードを設定するための関数(ES920LR3)
    def setting(self, bw, sf):

        self.enc_write('config\r\n') # 'config\r\n'を送信(「'config\r\n'→リセット」で通信モードから設定モードへ)
        self.s.flush() # 残りのデータが影響しないようにバッファデータを捨てる
        print('Please press the reset button')
        time.sleep(5) # 5秒間スリープ

        self.sendcmd('2\r\n') # '2'を送信(表示/入力方法をProcessorに指定)
        self.sendcmd('f 1\r\n') # 自ノードのネットワークアドレスを設定
        self.sendcmd('g ffff\r\n') # 送信先ノードネットワークアドレスの設定。ffffはブロードキャスト。
        self.sendcmd('d 2\r\n') # 無線チャンネル番号設定
        self.sendcmd('e 1916\r\n') # PANネットワークアドレス設定
        self.sendcmd('p 2\r\n') # RSSI付与設定(1:付与 2:付与しない)
        self.sendcmd('b %d\r\n' % bw) # 帯域幅を設定
        self.sendcmd('c %d\r\n' % sf) # 拡散率を設定
        self.sendcmd('q 2\r\n') # 通信モードを設定(1:Configuration 2:Operation)
        self.sendcmd('w\r\n') # 設定値保存
        self.sendcmd('z\r\n') # 実行

        print('LoRa module set to new mode') # 'LoRa module set to new mode'を表示
        time.sleep(1) # 1秒間スリープ
        sys.stdout.flush() #print文を強制的に吐き出す

    def sendcmd(self, cmd):

        # print(cmd)
        self.enc_write(cmd)  # 文字列を送信　　　　　　　　　　　　　　　　　　　　　　　　　　　　　　　　　　　　　　　
        # print('OK')
        t = time.time()  # 現在の時刻を格納

        while (True):  # 無限ループ
            # 応答が適切に受信されなかった場合のタイムアウト処理
            if (time.time() - t) > 5:  # 文字列を送信してから５秒以上経過していたら
                print('panic: %s' % cmd)  # "panic" メッセージを表示
                exit()  # プログラム終了

            line = self.readline()  # １行の応答を読み取る
            if 'OK' in self.printable(line):  # 応答文字列に'OK'が含まれていたら
                print(line)
                return True  # 'True'を返し、コマンドの処理の成功を表す
            elif 'NG' in self.printable(line):  # 応答文字列に'NG'が含まれていたら
                print(line)
                return False  # 'False'を返し、コマンドの処理の失敗を表す



def main():
    lr = LoRa()
    while True:
        data = lr.parse(lr.readline())
        print(data)

if __name__ == "__main__":
    main()
