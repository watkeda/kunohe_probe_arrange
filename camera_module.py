import time
import cv2
import TIS

class Camera:
    """
    カメラの設定・撮影の機能が実装されたクラス
    """

    def __init__(self, camera_id, expo, gain, w, h):
        """
        カメラの初期化
        """
        self.w = w  # 画像解像度（X）
        self.h = h  # 画像解像度（Y）

        # TISクラスの定義
        self.Tis = TIS.TIS()

        # カメラの設定値（解像度, FPS, フォーマット）の定義
        self.Tis.openDevice(camera_id, self.w, self.h, "60/1", TIS.SinkFormats.GRAY8, False)

        # 各種カメラ設定
        self.Tis.Set_Property("BlackLevel", 0.0)
        self.Tis.Set_Property("GainAuto", "Off")
        self.Tis.Set_Property("Gain", gain)
        self.Tis.Set_Property("ExposureAuto", "Off")
        self.Tis.Set_Property("ExposureTime", expo)
        self.Tis.Set_Property("TriggerMode", "Off")

        # カメラの接続開始
        self.Tis.Start_pipeline()
        time.sleep(1)

    def __del__(self):
        """
        カメラの後処理
        """
        self.Tis.Stop_pipeline()

    def get_img(self):
        """
        カメラで静止画像を撮影する関数
        """
        for _ in range(1):
            while True:
                if self.Tis.Snap_image(1):
                    img = self.Tis.Get_image()
                    break
        return img
