def decoder(msg):
    """
    Arduinoからのメッセージをデコード
    """
    return msg.decode().rstrip('\r\n').split('\r\n')


def send_to_arduino(ser, msg):
    """
    Arduinoへメッセージを送信
    """
    print("Arduinoへ送信したもの" + str(msg))
    ser.write(bytes(msg, encoding='ascii'))
    ser.flush()
    print("送信完了")


def receive_from_arduino(ser):
    """
    Arduinoからメッセージを受信しデコードして返す
    """
    while True:
        if ser.in_waiting > 0:
            msg = ser.readline()
            break

    print("受信完了")
    msg = decoder(msg)
    print("受信内容： " + str(msg))
    return msg
