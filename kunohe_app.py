#   九戸精密　プローブ個品整列
#   プローブ、プランジャ1、スプリング、プランジャ2の順に整列
#   75 x75のシートに100セット配置（ヨコ4列、タテ25行）
#   -----------------------------------------
#   2026/2/5
#   カメラ2　解像度を3072 x 2048に変更（バレル左端位置は未反映）
#   各部品の左右どちらが０°になるべきか確認
#   部品ごとのオフセットX→Yに修正
#   -----------------------------------------
#   
import itertools
import os
import math
import threading
import TIS
import cv2
import time
import serial
import numpy as np
from tkinter import *
from tkinter import ttk
from tkinter import filedialog
import tkinter as tk # Varを扱うため追加
from PIL import ImageTk, Image
import json

# 自作のライブラリー 
from camera_module import Camera
# from file_utils import save_counts_to_json, load_counts_from_json
from arduino_utils import send_to_arduino, receive_from_arduino
from image_utils import (find_midpoint, find_length, find_length_box,
    find_terminal_angle, find_angle, filter,
    circle_level_calc, get_coords)



class Kunohe_App(ttk.Frame):

    # # ロボットとカメラの位置合わせの値(2025/12/15)
    # CAMERA01_CENTER_FIND_X = -4.8
    # CAMERA01_CENTER_FIND_Y = -4.5
    # CAMERA01_ROBOT_TEACH_X = 61.3 
    # CAMERA01_ROBOT_TEACH_Y = 109.0 
    # CAMERA01_PIXEL = 0.00895
    # CAMERA01_ANGLE = 0.5


    # ロボットとカメラの位置合わせの値(2025/12/18)
    CAMERA01_CENTER_FIND_X = 63.8
    CAMERA01_CENTER_FIND_Y = -0.5

    # CAMERA01_ROBOT_TEACH_X = 62.3 
    # CAMERA01_ROBOT_TEACH_Y = 109.4
    CAMERA01_ROBOT_TEACH_X = 72.2
    CAMERA01_ROBOT_TEACH_Y = 114.4

    # WDが遠くなる→視野が広くなる→ピクセルあたりの大きさは大きくなる
    # シャフト60mm＋アクリル5mmのとき or シャフト65mmのとき
    CAMERA01_PIXEL = 0.00886 
    # CAMERA01_PIXEL = 0.00895 

    # ロボットXY軸とカメラXY軸のズレ
    CAMERA01_ANGLE = 0.5

    # UIのサイズ
    # WINDOW_WIDTH = 1920
    WINDOW_WIDTH = 2100
    WINDOW_HEIGHT = 1080

    # --- タテヨコに配置する数(20 x 5なら100セット並べる) ---
    ARRANGE_ROW_NUM = 25
    ARRANGE_COLUMN_NUM = 4

    # --- タテヨコに配置するピッチ(mm) ---
    ARRANGE_ROW_PITCH = 2.5
    ARRANGE_COLUMN_PITCH = 13
    # ARRANGE_COLUMN_PITCH = 10

    # --- 初期位置（部品1） ---
    INI_X = 115
    INI_Y = -100

    # --- 部品ごとのYオフセット（１つめの部品とのY軸相対距離） ---
    # 左に並べる＝ Y軸マイナス方向
    PART_Y_OFFSET = {
        "barrel":   0.0,
        "plunger1": -3.0,
        "spring":   -5.5,
        "plunger2": -8.25,
}

    def __init__(self, master):
        """
        UIの初期化
        """
        super().__init__(master)

        # ウィンドウの初期化
        self.init_window()

        # 実行ファイルのアドレスを取得
        self.abs_path = os.path.abspath(__file__)
        # ファイルの入っているディレクトリを指定する
        self.abs_directory = os.path.dirname(self.abs_path)

        # ウィジェットの作成
        self.create_widgets()

        # カメラの初期化
        self.camera1 = Camera("39420075", 10000, 0, 2048, 2048)
        self.camera2 = Camera("10220254", 200000, 0, 3072, 2048)

        # Arduinoとの通信初期化
        self.ser = serial.Serial('/dev/ttyACM0', 115200, timeout=0.1)
        
        # ESP32との通信初期化
        self.ser_esp32 = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.1)

        # UI表示画像の初期化
        self.photo_cam1 = None
        self.photo_cam2 = None

        # 画像＆ロボット処理の実行
        self.th_inspection = threading.Thread(target=self.start_operation)
        self.th_inspection.setDaemon(True)
        self.th_inspection.start()

    
    def init_window(self):
        """Windowの初期化"""
        self.master.title('Kunohe')
        # self.master.geometry('490x1080')
        self.master.geometry('1650x800')
        self.event2canvas = lambda e, c: (c.canvasx(e.x), c.canvasy(e.y))

    
    def run_motor1(self):
        """モーター1動作"""
        if not self.ser_esp32.is_open:
            print("ESP32ポートが開いていません")
            return

        self.ser_esp32.write(b"55,0\n")
        print("モーター1 55%開始")
        # 2秒後に停止
        self.frame_buttons_parts.after(2000, lambda: self.ser_esp32.write(b"0,0\n"))

    def run_motor2(self):
        """モーター2動作"""
        if not self.ser_esp32.is_open:
            print("ESP32ポートが開いていません")
            return

        self.ser_esp32.write(b"0,55\n")
        print("モーター2 55%開始")
        # 2秒後に停止
        self.frame_buttons_parts.after(2000, lambda: self.ser_esp32.write(b"0,0\n"))

    def create_widgets(self):
        """
        ウィジェットの作成
        """
        self.part_buttons = {}
        self.parts_selected = 0 # バレル=1、 プランジャ1=2、 スプリング=3、プランジャ2=4

        # --- 各部品の配置数カウント ---
        self.barrel_place_count = 0
        self.plunger1_place_count = 0
        self.spring_place_count = 0
        self.plunger2_place_count = 0

        # 対象部品切り替えボタンを配置
        self.frame_buttons_parts = Frame(self.master)
        # --- 部品切替ラベル（1行目）---
        ttk.Label(self.frame_buttons_parts, text="部品切替").grid(row=0, column=0)

        self.frame_buttons_parts.grid(row=0, column=0, padx=5, pady=3, sticky=W)
        # 製品フラグ保持用（必要に応じて自分のコードに合わせて変更）
        # self.parts_flag = StringVar(value=" ")  # 初期値空欄
        self.parts_flag = StringVar(value="barrel")  # 初期値バレル

        # ボタン押下で product_flag を切り替える関数
        def set_parts(flag):
            # ボタンの色
            NORMAL_BG = "#f0f0f0"   # 通常色（環境によって微調整）
            SELECT_BG = "yellow"   # 選択中

            self.parts_flag.set(flag)
            print("選択された部品:", flag)
            # 全ボタンを通常色に戻す
            for btn in self.part_buttons.values():
                btn.config(bg=NORMAL_BG)

            # 選択されたボタンだけ黄色
            self.part_buttons[flag].config(bg=SELECT_BG)

        # --- 各部品切り替えボタン ---
        btn_barrel = Button(self.frame_buttons_parts, text="バレル",
                            command=lambda: set_parts("barrel"), width=8)
        btn_plunger1 = Button(self.frame_buttons_parts, text="プランジャ1",
                            command=lambda: set_parts("plunger1"), width=8)
        btn_spring = Button(self.frame_buttons_parts, text="スプリング",
                            command=lambda: set_parts("spring"), width=8)
        btn_plunger2 = Button(self.frame_buttons_parts, text="プランジャ2",
                            command=lambda: set_parts("plunger2"), width=8)

        # グリッドで横並びに配置
        btn_barrel.grid(row=0, column=1, padx=2)
        btn_plunger1.grid(row=0, column=2, padx=2)
        btn_spring.grid(row=0, column=3, padx=2)
        btn_plunger2.grid(row=0, column=4, padx=2)

        # 追加
        self.part_buttons["barrel"] = btn_barrel
        self.part_buttons["plunger1"] = btn_plunger1
        self.part_buttons["spring"] = btn_spring
        self.part_buttons["plunger2"] = btn_plunger2
        self.part_buttons[self.parts_flag.get()].config(bg="yellow")

        # --- 部品カウント　ラベル（2行目）---
        ttk.Label(self.frame_buttons_parts, text="カウント").grid(row=1, column=0)

        # ---- Spinbox用Int変数を準備 ----
        # self.barrel_count_var = tk.IntVar(value=0)
        # self.plunger1_count_var = tk.IntVar(value=0)
        # self.spring_count_var = tk.IntVar(value=0)
        # self.plunger2_count_var = tk.IntVar(value=0)

        self.barrel_count_var = tk.IntVar(value=self.barrel_place_count)
        self.plunger1_count_var = tk.IntVar(value=self.plunger1_place_count)
        self.spring_count_var = tk.IntVar(value=self.spring_place_count)
        self.plunger2_count_var = tk.IntVar(value=self.plunger2_place_count)

        self.load_counts_from_json()

        # ---- カウント用Spinbox、リセットボタン作成 ----
        self.create_spinbox_parts_count(self.frame_buttons_parts, "Barrel", self.barrel_count_var, 1)
        self.create_spinbox_parts_count(self.frame_buttons_parts, "Plunger1", self.plunger1_count_var, 2)
        self.create_spinbox_parts_count(self.frame_buttons_parts, "Spring", self.spring_count_var, 3)
        self.create_spinbox_parts_count(self.frame_buttons_parts, "Plunger2", self.plunger2_count_var, 4)
        Button(self.frame_buttons_parts, text="リセット",command=self.reset_counts, width=8).grid(row=1, column=5, padx=5)

        # ---- カウント変更操作時イベント ----
        self.barrel_count_var.trace_add("write", self.update_counts)
        self.plunger1_count_var.trace_add("write", self.update_counts)
        self.spring_count_var.trace_add("write", self.update_counts)
        self.plunger2_count_var.trace_add("write", self.update_counts)

        # --- モーター振動数カウント ---
        self.mortor_count = 0
        self.mortor_count_limit = 8

        # --- モーター動作ボタン ---
        Button(self.frame_buttons_parts, text="モーター1",
            command=self.run_motor1,
            width=8).grid(row=2, column=0, pady=5)

        Button(self.frame_buttons_parts, text="モーター2",
            command=self.run_motor2,
            width=8).grid(row=2, column=1, pady=5)

        # カメラ1用フレーム
        self.frame_image_cam1 = LabelFrame(self.master)
        self.frame_image_cam1.grid(row=1, column=0, padx=5, pady=3, sticky=N)
        self.frame_image_cam1.configure(text='Camera1', width=int(500), height=int(500))
        self.frame_image_cam1.grid_propagate(0)

        self.canvas_image_cam1 = Canvas(self.frame_image_cam1)
        self.canvas_image_cam1.configure(width=int(470), height=int(470))
        self.canvas_image_cam1.grid(column=0, row=0, padx=0, pady=0, sticky=W+E)

        # カメラ2用フレーム
        self.frame_image_cam2 = LabelFrame(self.master)
        self.frame_image_cam2.grid(row=1, column=1, padx=5, pady=3, sticky=N)
        self.frame_image_cam2.configure(text='Camera2', width=int(970), height=int(660))
        self.frame_image_cam2.grid_propagate(0)

        self.canvas_image_cam2 = Canvas(self.frame_image_cam2)
        self.canvas_image_cam2.configure(width=int(940), height=int(630))
        self.canvas_image_cam2.grid(column=0, row=0, padx=0, pady=0, sticky=W+E)


    def create_spinbox_parts_count(self, parent, label, var, col):
        """配置カウント表示boxを作成"""
        ttk.Spinbox(parent, from_=0, to=100, width=5, textvariable=var)\
            .grid(row=1, column=col)

    def update_counts(self, *args):
        """Spinbox変更時に内部カウントへ反映"""
        # 入力の瞬間、一瞬 """ になるため対策
        try:
            self.barrel_place_count = int(self.barrel_var.get())
        except:
            pass

        if(self.plunger1_count_var.get() != ""):
            self.plunger1_place_count = self.plunger1_count_var.get()
        if(self.spring_count_var.get() != ""):
            self.spring_place_count = self.spring_count_var.get()
        if(self.plunger2_count_var.get() != ""):
            self.plunger2_place_count = self.plunger2_count_var.get()

    def reset_counts(self):
        self.barrel_place_count = 0
        self.plunger1_place_count = 0
        self.spring_place_count = 0
        self.plunger2_place_count = 0

        self.barrel_count_var.set(0)
        self.plunger1_count_var.set(0)
        self.spring_count_var.set(0)
        self.plunger2_count_var.set(0)

        # カウント数を保存
        self.save_counts_to_json()
        print("全カウントをリセット、jsonファイルもリセットしました")

    def save_counts_to_json(self):
        data = {
            "barrel_count": self.barrel_place_count,
            "plunger1_count": self.plunger1_place_count,
            "spring_count": self.spring_place_count,
            "plunger2_count": self.plunger2_place_count}

        file_path = "/home/hirose/kunohe/parts_count.json"

        # if file_path:
        with open(file_path, "w") as f:
            json.dump(data, f, indent=4)

        print("保存完了:", file_path)

    def load_counts_from_json(self):

        file_path = "/home/hirose/kunohe/parts_count.json"

        if file_path:
            with open(file_path, "r") as f:
                data = json.load(f)

            # 内部変数更新
            self.barrel_place_count = data.get("barrel_count", 0)
            self.plunger1_place_count = data.get("plunger1_count", 0)
            self.spring_place_count = data.get("spring_count", 0)
            self.plunger2_place_count = data.get("plunger2_count", 0)

            # Spinboxへ反映（超重要）
            self.barrel_count_var.set(self.barrel_place_count)
            self.plunger1_count_var.set(self.plunger1_place_count)
            self.spring_count_var.set(self.spring_place_count)
            self.plunger2_count_var.set(self.plunger2_place_count)

            print("読み込み完了:", file_path)
        else:
            print("カウントjsonファイルは存在しません。新規開始。")

    def get_barrel_pick_position(self): # バレル
        """
        カメラ１用：ピックするワークの位置情報算出
        """
        # カメラの中心座標
        center_x = 1024
        center_y = 1024

        # ロボットへ送信する値の初期化
        cx = 0
        cy = 0
        angle = 0
        found_parts = 0
        feeder_flag = 0

        parts_flag = self.parts_flag.get()
        self.parts_selected = 1 # バレル=1、 プランジャ1=2、 スプリング=3、プランジャ2=4

        # ロボットへ送信するリストの初期化
        pick_position_info = [cx, cy, angle, found_parts, feeder_flag, self.parts_selected]

        # カメラ１の画像取得
        img = self.camera1.get_img()

        # 結果画像の作成
        img_result = img.copy()
        img_result = cv2.cvtColor(img, cv2.COLOR_GRAY2RGB)

        # メディアン処理
        img = cv2.medianBlur(img, 5)

        # ２値化処理
        __, img = cv2.threshold(img, 180, 255, cv2.THRESH_BINARY)

        if(parts_flag != "spring"):
            # モルフォロジー閉処理
            kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (11, 11))
            img = cv2.morphologyEx(img, cv2.MORPH_CLOSE, kernel)

        cv2.imwrite(self.abs_directory + "/img1.png", img)

        # 輪郭抽出
        contours, hierarchy = cv2.findContours(img, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)

        # ロボットでピックするワークの検出
        for i, cnt in enumerate(contours):
            # 面積
            area = cv2.contourArea(cnt)
            # 最小外接円（中心座標と半径）
            (circle_x, circle_y), radius = cv2.minEnclosingCircle(cnt)
            # print("area, radius", area, radius)

            # 最小四角形
            rect = cv2.minAreaRect(cnt)
            (cx, cy), (w, h), angle = rect
            cx, cy, w, h = map(int, (cx, cy, w, h))

            if 550 < cx < 1948 and 100 < cy < 1948: # 画面端・受皿ケース端でない
                long_side = max(w, h)
                short_side = min(w, h)
                # if 15 < w < 400 and 15 < h < 400:
                if 30 < short_side < 50 and 320 < long_side < 380 and 11000 < area <16000 :
                    # print("cx, cy, w, h",cx, cy, w, h)

                    # チェックした部品の中心を残しておく
                    CHECK_RADIUS = int(long_side * 0.6)  # 部品より少し広め
                    cv2.circle(img_result, (cx, cy), CHECK_RADIUS, (255, 0, 0), 2)

                    # 部品の中心点に対して円範囲を指定
                    # 円範囲内の黒pxを見て、近くにワークがないことを確認
                    # 部品の中心点に対して円を描画

                    mask = np.zeros(img.shape, dtype=np.uint8)
                    cv2.circle(mask, (cx, cy), CHECK_RADIUS, 255, -1)

                    # 円内の画素を抽出
                    masked = cv2.bitwise_and(img, mask)
                    # 円内の白画素数
                    white_pixels = cv2.countNonZero(masked)
                    # 円内総画素数
                    total_pixels = cv2.countNonZero(mask)
                    # 黒画素数（部品）
                    black_pixels = total_pixels - white_pixels

                    ALLOW_MARGIN = 1.2  # シルエット面積に30%余裕
                    if black_pixels > area * ALLOW_MARGIN:
                        continue  # 近くに別部品あり → 除外

                    found_parts = 1 # ワーク検出

                    box = cv2.boxPoints(rect)
                    box = np.int0(box)
                    coordinate2, coordinate1, x_box_mid, y_box_mid, x_mid2, y_mid2,  = find_length_box(box)
                    angle = find_angle(coordinate1)

                    pick_position_info = [(cx-center_x), (cy-center_y), angle, found_parts, feeder_flag, self.parts_selected]

                    cv2.drawContours(img_result, [box], 0, (0, 255, 0), 5)
                    cv2.circle(img_result, (int(cx), int(cy)), int(10), [0, 0, 255], -1)
                    break
        print("pick position info: " + str(pick_position_info))

        # UIに結果画像を出力
        img_result = cv2.resize(img_result, (470, 470))
        # --- 文字描画 ---
        if(found_parts == 0):
            cv2.putText(img_result, "Result: not found", (10, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)

        if(found_parts == 1):
            cv2.putText(img_result, "Result: found", (10, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "area: " + str(int(area)), (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "radius: " + str(int(radius)), (10, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "position: (" + str(cx) + " , " + str(cy) + ")", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "size: (" + str(w) + " x " + str(h) + ")", (10, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "angle: "+ str(int(angle)), (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
        # cv2.putText(img_result, text, position, font, font_scale, color, thickness, cv2.LINE_AA)
        cv2.imwrite(self.abs_directory + "/result1.png", img_result)

        self.photo_cam1 = ImageTk.PhotoImage(image=Image.fromarray(img_result))
        self.canvas_image_cam1.create_image(0, 0, image=self.photo_cam1, anchor=NW)

        return pick_position_info

    def get_plunger1_pick_position(self):
        """
        カメラ１用：ピックするワークの位置情報算出
        """
        # カメラの中心座標
        center_x = 1024
        center_y = 1024

        # ロボットへ送信する値の初期化
        cx = 0
        cy = 0
        angle = 0
        found_parts = 0
        feeder_flag = 0

        parts_flag = self.parts_flag.get()
        self.parts_selected = 2 # バレル=1、 プランジャ1=2、 スプリング=3、プランジャ2=4

        # ロボットへ送信するリストの初期化
        pick_position_info = [cx, cy, angle, found_parts, feeder_flag, self.parts_selected]

        # カメラ１の画像取得
        img = self.camera1.get_img()

        # 結果画像の作成
        img_result = img.copy()
        img_result = cv2.cvtColor(img, cv2.COLOR_GRAY2RGB)

        # メディアン処理
        img = cv2.medianBlur(img, 5)

        # ２値化処理
        __, img = cv2.threshold(img, 180, 255, cv2.THRESH_BINARY)

        if(parts_flag != "spring"):
            # モルフォロジー閉処理
            kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (11, 11))
            img = cv2.morphologyEx(img, cv2.MORPH_CLOSE, kernel)

        cv2.imwrite(self.abs_directory + "/img1.png", img)

        # 輪郭抽出
        contours, hierarchy = cv2.findContours(img, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)

        # ロボットでピックするワークの検出
        for i, cnt in enumerate(contours):
            # 面積
            area = cv2.contourArea(cnt)
            # 最小外接円（中心座標と半径）
            (circle_x, circle_y), radius = cv2.minEnclosingCircle(cnt)
            # print("area, radius", area, radius)

            # 最小四角形
            rect = cv2.minAreaRect(cnt)
            (cx, cy), (w, h), angle = rect
            cx, cy, w, h = map(int, (cx, cy, w, h))

            if 550 < cx < 1948 and 100 < cy < 1948: # 画面端・受皿ケース端でない
                long_side = max(w, h)
                short_side = min(w, h)

                if 20 < short_side < 40 and 90 < long_side < 150 and 2000 < area <3000 :
                    # plunger1
                    # print("cx, cy, w, h",cx, cy, w, h)

                    # チェックした部品の中心を残しておく
                    CHECK_RADIUS = int(long_side * 2.0)  # 部品より大きく
                    cv2.circle(img_result, (cx, cy), CHECK_RADIUS, (255, 0, 0), 2)

                    # 部品の中心点に対して円範囲を指定
                    # 円範囲内の黒pxを見て、近くにワークがないことを確認
                    # 部品の中心点に対して円を描画

                    mask = np.zeros(img.shape, dtype=np.uint8)
                    cv2.circle(mask, (cx, cy), CHECK_RADIUS, 255, -1)

                    # 円内の画素を抽出
                    masked = cv2.bitwise_and(img, mask)
                    # 円内の白画素数
                    white_pixels = cv2.countNonZero(masked)
                    # 円内総画素数
                    total_pixels = cv2.countNonZero(mask)
                    # 黒画素数（部品）
                    black_pixels = total_pixels - white_pixels

                    ALLOW_MARGIN = 1.3  # 30%余裕
                    if black_pixels > area * ALLOW_MARGIN:
                        continue  # 近くに別部品あり → 除外

                    found_parts = 1 # ワーク検出

                    box = cv2.boxPoints(rect)
                    box = np.int0(box)
                    coordinate2, coordinate1, x_box_mid, y_box_mid, x_mid2, y_mid2,  = find_length_box(box)
                    angle = find_angle(coordinate1)

                    pick_position_info = [(cx-center_x), (cy-center_y), angle, found_parts, feeder_flag, self.parts_selected]

                    cv2.drawContours(img_result, [box], 0, (0, 255, 0), 5)
                    cv2.circle(img_result, (int(cx), int(cy)), int(10), [0, 0, 255], -1)
                    break
        print("pick position info: " + str(pick_position_info))

        # UIに結果画像を出力
        img_result = cv2.resize(img_result, (470, 470))
        # --- 文字描画 ---
        if(found_parts == 0):
            cv2.putText(img_result, "Result: not found", (10, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)

        if(found_parts == 1):
            cv2.putText(img_result, "Result: found", (10, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "area: " + str(int(area)), (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "radius: " + str(int(radius)), (10, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "position: (" + str(cx) + " , " + str(cy) + ")", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "size: (" + str(w) + " x " + str(h) + ")", (10, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "angle: "+ str(int(angle)), (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
        # cv2.putText(img_result, text, position, font, font_scale, color, thickness, cv2.LINE_AA)
        cv2.imwrite(self.abs_directory + "/result1.png", img_result)

        self.photo_cam1 = ImageTk.PhotoImage(image=Image.fromarray(img_result))
        self.canvas_image_cam1.create_image(0, 0, image=self.photo_cam1, anchor=NW)

        # time.sleep(1.0) # 確認時の一時wait

        return pick_position_info

    def get_spring_pick_position(self):
        """
        カメラ１用：ピックするワークの位置情報算出
        """
        # カメラの中心座標
        center_x = 1024
        center_y = 1024

        # ロボットへ送信する値の初期化
        cx = 0
        cy = 0
        angle = 0
        found_parts = 0
        feeder_flag = 0

        parts_flag = self.parts_flag.get()
        self.parts_selected = 3 # バレル=1、 プランジャ1=2、 スプリング=3、プランジャ2=4
        
        # ロボットへ送信するリストの初期化
        pick_position_info = [cx, cy, angle, found_parts, feeder_flag, self.parts_selected]

        # カメラ１の画像取得
        img = self.camera1.get_img()

        # 結果画像の作成
        img_result = img.copy()
        img_result = cv2.cvtColor(img, cv2.COLOR_GRAY2RGB)

        # メディアン処理
        img = cv2.medianBlur(img, 5)

        # ２値化処理
        __, img = cv2.threshold(img, 180, 255, cv2.THRESH_BINARY)

        # if(parts_flag != "spring"):
        #     # モルフォロジー閉処理
        #     kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (11, 11))
        #     img = cv2.morphologyEx(img, cv2.MORPH_CLOSE, kernel)

        cv2.imwrite(self.abs_directory + "/img1.png", img)

        # 輪郭抽出
        contours, hierarchy = cv2.findContours(img, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)

        # ロボットでピックするワークの検出
        for i, cnt in enumerate(contours):
            # 面積
            area = cv2.contourArea(cnt)
            # 最小外接円（中心座標と半径）
            (circle_x, circle_y), radius = cv2.minEnclosingCircle(cnt)
            # print("area, radius", area, radius)

            # 最小四角形
            rect = cv2.minAreaRect(cnt)
            (cx, cy), (w, h), angle = rect
            cx, cy, w, h = map(int, (cx, cy, w, h))

            if 550 < cx < 1948 and 100 < cy < 1948: # 画面端・受皿ケース端でない
                long_side = max(w, h)
                short_side = min(w, h)

                if 15 < short_side < 35 and 200 < long_side < 300 and 3000 < area <5000 :
                    # spring
                    # print("cx, cy, w, h",cx, cy, w, h)

                    # チェックした部品の中心を残しておく
                    CHECK_RADIUS = int(long_side * 1.0)  # 部品より大きく
                    cv2.circle(img_result, (cx, cy), CHECK_RADIUS, (255, 0, 0), 2)

                    # 部品の中心点に対して円範囲を指定
                    # 円範囲内の黒pxを見て、近くにワークがないことを確認
                    # 部品の中心点に対して円を描画

                    mask = np.zeros(img.shape, dtype=np.uint8)
                    cv2.circle(mask, (cx, cy), CHECK_RADIUS, 255, -1)

                    # 円内の画素を抽出
                    masked = cv2.bitwise_and(img, mask)
                    # 円内の白画素数
                    white_pixels = cv2.countNonZero(masked)
                    # 円内総画素数
                    total_pixels = cv2.countNonZero(mask)
                    # 黒画素数（部品）
                    black_pixels = total_pixels - white_pixels

                    ALLOW_MARGIN = 1.3  # 30%余裕
                    if black_pixels > area * ALLOW_MARGIN:
                        continue  # 近くに別部品あり → 除外

                    found_parts = 1 # ワーク検出

                    box = cv2.boxPoints(rect)
                    box = np.int0(box)
                    coordinate2, coordinate1, x_box_mid, y_box_mid, x_mid2, y_mid2,  = find_length_box(box)
                    angle = find_angle(coordinate1)

                    pick_position_info = [(cx-center_x), (cy-center_y), angle, found_parts, feeder_flag, self.parts_selected]

                    cv2.drawContours(img_result, [box], 0, (0, 255, 0), 5)
                    cv2.circle(img_result, (int(cx), int(cy)), int(10), [0, 0, 255], -1)
                    break
        print("pick position info: " + str(pick_position_info))

        # UIに結果画像を出力
        img_result = cv2.resize(img_result, (470, 470))
        # --- 文字描画 ---
        if(found_parts == 0):
            cv2.putText(img_result, "Result: not found", (10, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)

        if(found_parts == 1):
            cv2.putText(img_result, "Result: found", (10, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "area: " + str(int(area)), (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "radius: " + str(int(radius)), (10, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "position: (" + str(cx) + " , " + str(cy) + ")", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "size: (" + str(w) + " x " + str(h) + ")", (10, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "angle: "+ str(int(angle)), (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
        # cv2.putText(img_result, text, position, font, font_scale, color, thickness, cv2.LINE_AA)
        cv2.imwrite(self.abs_directory + "/result1.png", img_result)

        self.photo_cam1 = ImageTk.PhotoImage(image=Image.fromarray(img_result))
        self.canvas_image_cam1.create_image(0, 0, image=self.photo_cam1, anchor=NW)

        return pick_position_info

    def get_plunger2_pick_position(self):
        """
        カメラ１用：ピックするワークの位置情報算出
        """
        # カメラの中心座標
        center_x = 1024
        center_y = 1024

        # ロボットへ送信する値の初期化
        cx = 0
        cy = 0
        angle = 0
        found_parts = 0
        feeder_flag = 0

        parts_flag = self.parts_flag.get()
        self.parts_selected = 4 # バレル=1、 プランジャ1=2、 スプリング=3、プランジャ2=4
        
        # ロボットへ送信するリストの初期化
        pick_position_info = [cx, cy, angle, found_parts, feeder_flag, self.parts_selected]

        # カメラ１の画像取得
        img = self.camera1.get_img()

        # 結果画像の作成
        img_result = img.copy()
        img_result = cv2.cvtColor(img, cv2.COLOR_GRAY2RGB)

        # メディアン処理
        img = cv2.medianBlur(img, 5)

        # ２値化処理
        __, img = cv2.threshold(img, 180, 255, cv2.THRESH_BINARY)

        # if(parts_flag != "spring"):
        #     # モルフォロジー閉処理
        #     kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (11, 11))
        #     img = cv2.morphologyEx(img, cv2.MORPH_CLOSE, kernel)

        cv2.imwrite(self.abs_directory + "/img1.png", img)

        # 輪郭抽出
        contours, hierarchy = cv2.findContours(img, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)

        # ロボットでピックするワークの検出
        for i, cnt in enumerate(contours):
            # 面積
            area = cv2.contourArea(cnt)
            # 最小外接円（中心座標と半径）
            (circle_x, circle_y), radius = cv2.minEnclosingCircle(cnt)
            # print("area, radius", area, radius)

            # 最小四角形
            rect = cv2.minAreaRect(cnt)
            (cx, cy), (w, h), angle = rect
            cx, cy, w, h = map(int, (cx, cy, w, h))

            if 550 < cx < 1948 and 100 < cy < 1948: # 画面端・受皿ケース端でない
                long_side = max(w, h)
                short_side = min(w, h)

                if 25 < short_side < 45 and 150 < long_side < 300 and 4000 < area < 7000 :
                    # plunger2
                    # print("cx, cy, w, h",cx, cy, w, h)

                    # チェックした部品の中心を残しておく
                    CHECK_RADIUS = int(long_side * 0.8)  # 部品より大きく
                    cv2.circle(img_result, (cx, cy), CHECK_RADIUS, (255, 0, 0), 2)

                    # 部品の中心点に対して円範囲を指定
                    # 円範囲内の黒pxを見て、近くにワークがないことを確認
                    # 部品の中心点に対して円を描画

                    mask = np.zeros(img.shape, dtype=np.uint8)
                    cv2.circle(mask, (cx, cy), CHECK_RADIUS, 255, -1)

                    # 円内の画素を抽出
                    masked = cv2.bitwise_and(img, mask)
                    # 円内の白画素数
                    white_pixels = cv2.countNonZero(masked)
                    # 円内総画素数
                    total_pixels = cv2.countNonZero(mask)
                    # 黒画素数（部品）
                    black_pixels = total_pixels - white_pixels

                    ALLOW_MARGIN = 1.3  # 30%余裕
                    if black_pixels > area * ALLOW_MARGIN:
                        continue  # 近くに別部品あり → 除外

                    found_parts = 1 # ワーク検出

                    box = cv2.boxPoints(rect)
                    box = np.int0(box)
                    coordinate2, coordinate1, x_box_mid, y_box_mid, x_mid2, y_mid2,  = find_length_box(box)
                    angle = find_angle(coordinate1)

                    pick_position_info = [(cx-center_x), (cy-center_y), angle, found_parts, feeder_flag, self.parts_selected]

                    cv2.drawContours(img_result, [box], 0, (0, 255, 0), 5)
                    cv2.circle(img_result, (int(cx), int(cy)), int(10), [0, 0, 255], -1)
                    break
        print("pick position info: " + str(pick_position_info))

        # UIに結果画像を出力
        img_result = cv2.resize(img_result, (470, 470))
        # --- 文字描画 ---
        if(found_parts == 0):
            cv2.putText(img_result, "Result: not found", (10, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)

        if(found_parts == 1):
            cv2.putText(img_result, "Result: found", (10, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "area: " + str(int(area)), (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "radius: " + str(int(radius)), (10, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "position: (" + str(cx) + " , " + str(cy) + ")", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "size: (" + str(w) + " x " + str(h) + ")", (10, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "angle: "+ str(int(angle)), (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
        # cv2.putText(img_result, text, position, font, font_scale, color, thickness, cv2.LINE_AA)
        cv2.imwrite(self.abs_directory + "/result1.png", img_result)

        self.photo_cam1 = ImageTk.PhotoImage(image=Image.fromarray(img_result))
        self.canvas_image_cam1.create_image(0, 0, image=self.photo_cam1, anchor=NW)

        return pick_position_info
    # ーーー↑カメラ１　検出確認↑ーーー

    # ーーー↓カメラ２　角度確認↓ーーー
    def get_spring_place_angle(self): #スプリング
        """
        カメラ２用：ワークの角度算出
        """
        # 置き位置計算用のリストを初期化
        place_angle_info = [0]

        # カメラの中心座標
        center_x = 1536
        center_y = 1024

        # ロボットへ送信する値の初期化
        cx = 0
        cy = 0
        gx = 0
        gy = 0
        angle = 0
        found_parts = 0
        feeder_flag = 0

        # ロボットへ送信するリストの初期化
        place_angle_info = [cx, cy, angle, found_parts, feeder_flag]

        # カメラ２の画像取得
        img = self.camera2.get_img()

        # 結果画像の作成
        img_result = img.copy()
        img_result = cv2.cvtColor(img, cv2.COLOR_GRAY2RGB)

        # ガウシアン処理
        img = cv2.GaussianBlur(img, (15, 15), 0)

        # メディアン処理
        img = cv2.medianBlur(img, 5)

        # ２値化処理
        __, img = cv2.threshold(img, 200, 255, cv2.THRESH_BINARY)
        cv2.imwrite(self.abs_directory + "/img2_th.png", img)

        # # モルフォロジー閉処理(なくてもスプリングの輪郭は)
        # kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (25, 25))
        # img = cv2.morphologyEx(img, cv2.MORPH_CLOSE, kernel)
        # cv2.imwrite(self.abs_directory + "/img2.png", img)

        # 輪郭抽出
        contours, hierarchy = cv2.findContours(img, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)

        # 面積が200以上の輪郭だけ抽出
        filtered_contours = [cnt for cnt in contours if cv2.contourArea(cnt) >= 200]

        # 有効な輪郭がない場合
        if len(filtered_contours) == 0:
            print("面積200以上の輪郭が見つかりませんでした")
            return place_angle_info
        # 合成
        all_points = np.vstack(filtered_contours)

        # ロボットでピックするワークの検出
        area = cv2.contourArea(all_points)

        # 最小外接円（中心座標と半径）
        (circle_x, circle_y), radius = cv2.minEnclosingCircle(all_points)

        # 最小四角形
        rect = cv2.minAreaRect(all_points) # 白の数なので、飛び飛びだと小さい
        
        (cx, cy), (w, h), angle = rect
        cx, cy, w, h = map(int, (cx, cy, w, h))
        # print("cx, cy, w, h",cx, cy, w, h)

        if 750 < radius < 1100: # スプリング

            # ワークが検出された際、１に設定
            found_parts = 1

            box = cv2.boxPoints(rect)
            box = np.int0(box)
            coordinate2, coordinate1, x_box_mid, y_box_mid, x_mid2, y_mid2,  = find_length_box(box)
            angle = find_angle(coordinate1)
            # print("angle", angle)

            # カメラ2用に変更すること
            place_angle_info = [(cx-center_x), (cy-center_y), angle, found_parts, feeder_flag]

            cv2.drawContours(img_result, [box], 0, (0, 255, 0), 5)
            cv2.circle(img_result, (int(cx), int(cy)), int(10), [0, 0, 255], -1)
                # break

        print("place_angle_info: " + str(place_angle_info))

        # UIに結果画像を出力
        # img_result = cv2.resize(img_result, (940, 940))
        img_result = cv2.resize(img_result, (930, 620))
        # --- 文字描画 ---
        if(found_parts == 0):
            cv2.putText(img_result, "Result: not found", (10, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)

        if(found_parts == 1):
            cv2.putText(img_result, "area:" + str(int(area)), (10, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "radius:" + str(int(radius)), (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "(" + str(w) + " x " + str(h) + ")", (10, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "angle:" + str(int(angle)), (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)

        cv2.imwrite(self.abs_directory + "/result2.png", img_result)

        self.photo_cam2 = ImageTk.PhotoImage(image=Image.fromarray(img_result))
        self.canvas_image_cam2.create_image(0, 0, image=self.photo_cam2, anchor=NW)

        return place_angle_info

    def get_plunger1_place_angle(self): # プランジャ1
        """
        カメラ２用：ワークの角度算出
        """
        # 置き位置計算用のリストを初期化
        # エラーにならないようゼロを入れておく
        # 角度検査結果を格納すること
        place_angle_info = [0]

        # カメラの中心座標
        center_x = 1536
        center_y = 1024

        # ロボットへ送信する値の初期化
        cx = 0
        cy = 0
        gx = 0
        gy = 0
        angle = 0
        found_parts = 0
        feeder_flag = 0

        found_head = 0

        # ロボットへ送信するリストの初期化
        place_angle_info = [cx, cy, angle, found_parts, feeder_flag]

        # カメラ２の画像取得
        img = self.camera2.get_img()

        # 結果画像の作成
        img_result = img.copy()
        img_result = cv2.cvtColor(img, cv2.COLOR_GRAY2RGB)

        # ガウシアン処理
        img = cv2.GaussianBlur(img, (5, 5), 0)

        # メディアン処理
        img = cv2.medianBlur(img, 5)

        # ２値化処理
        __, img = cv2.threshold(img, 200, 255, cv2.THRESH_BINARY)
        cv2.imwrite(self.abs_directory + "/img2_th.png", img)

        # モルフォロジー閉処理
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (11, 11))
        img = cv2.morphologyEx(img, cv2.MORPH_CLOSE, kernel)
        cv2.imwrite(self.abs_directory + "/img2.png", img)

        # 輪郭抽出
        contours, hierarchy = cv2.findContours(img, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)

        # 輪郭が1つも見つからない場合
        if contours is None or len(contours) == 0:
            print("輪郭が見つかりませんでした")
            return place_angle_info

        # ロボットでピックするワークの検出
        for i, cnt in enumerate(contours):
            area = cv2.contourArea(cnt)

            # 最小外接円（中心座標と半径）
            (circle_x, circle_y), radius = cv2.minEnclosingCircle(cnt)

            # 最小四角形
            rect = cv2.minAreaRect(cnt)
            
            (cx, cy), (w, h), angle_pre = rect
            cx, cy, w, h = map(int, (cx, cy, w, h))

            if (500 < radius < 750): # プランジャ1
                # ワークが検出された際、１に設定
                found_parts = 1

                box = cv2.boxPoints(rect)
                box = np.int0(box)
                coordinate2, coordinate1, x_box_mid, y_box_mid, x_mid2, y_mid2,  = find_length_box(box)
                angle = find_angle(coordinate1)

                cv2.drawContours(img_result, [box], 0, (0, 255, 0), 2)
                cv2.circle(img_result, (int(cx), int(cy)), int(10), [0, 0, 255], -1)

                # 部品の部分輪郭を探す
                for j, cnt2 in enumerate(contours):
                    area2 = cv2.contourArea(cnt2)

                    # 最小外接円（中心座標と半径）
                    (circle_x2, circle_y2), radius2 = cv2.minEnclosingCircle(cnt2)
        
                    if (120 < radius2 < 250)and (20000 < area2 < 50000): # プランジャ1 
                    # radius2 = 183, area2 = 35000

                        found_head = 1
                        cv2.circle(img_result, (int(circle_x2), int(circle_y2)), int(10), [255, 0, 0], -1)
                        cv2.drawContours(img_result, [cnt2], 0, (0, 255, 0), 5)
                        angle2 = np.degrees(np.arctan2(((-1) * (circle_y2 - cy)),(circle_x2 - cx)))

                        # 矢印を描画（赤または任意色で）
                        cv2.arrowedLine(
                            img_result,
                            (int(cx), int(cy)),
                            (int(circle_x2), int(circle_y2)),
                            color=(200, 200, 0),
                            thickness=5,
                            tipLength=0.1  # 矢印の先の割合
                        )                        

                        # ロボットに送る情報
                        # XY情報も送るが、配置先が固定のため必要ない
                        # place_angle_info = [(cx-center_x), (cy-center_y), angle2, found_head, feeder_flag]
                        place_angle_info = [0, 0, angle2, found_head, feeder_flag]
                        break
                break
        print("place_angle_info: " + str(place_angle_info))

        # UIに結果画像を出力
        img_result = cv2.resize(img_result, (930, 620))

        # --- 文字描画 ---
        if(found_parts == 1) and (found_head == 1):
            cv2.putText(img_result, "area:" + str(int(area)), (10, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "radius:" + str(int(radius)), (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "size: (" + str(w) + " x " + str(h) + ")", (10, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)

            cv2.putText(img_result, "area2:" + str(int(area2)), (10, 105), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "radius2:" + str(int(radius2)), (10, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "angle:" + str(int(angle2)), (10, 135), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)

        else: #(found_parts == 0)など
            cv2.putText(img_result, "Result: not found", (10, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)

        cv2.imwrite(self.abs_directory + "/result2.png", img_result)

        self.photo_cam2 = ImageTk.PhotoImage(image=Image.fromarray(img_result))
        self.canvas_image_cam2.create_image(0, 0, image=self.photo_cam2, anchor=NW)

        return place_angle_info


    def get_plunger2_place_angle(self): # プランジャ2
        """
        カメラ２用：ワークの角度算出
        """
        # 置き位置計算用のリストを初期化
        place_angle_info = [0]

        # カメラの中心座標
        center_x = 1536
        center_y = 1024

        # ロボットへ送信する値の初期化
        cx = 0
        cy = 0
        gx = 0
        gy = 0
        angle = 0
        found_parts = 0
        feeder_flag = 0

        found_head = 0

        # ロボットへ送信するリストの初期化
        place_angle_info = [cx, cy, angle, found_parts, feeder_flag]

        # カメラ２の画像取得
        img = self.camera2.get_img()

        # 結果画像の作成
        img_result = img.copy()
        img_result = cv2.cvtColor(img, cv2.COLOR_GRAY2RGB)

        # ガウシアン処理
        # img = cv2.GaussianBlur(img, (15, 15), 0)
        img = cv2.GaussianBlur(img, (5, 5), 0)

        # メディアン処理
        img = cv2.medianBlur(img, 5)

        # ２値化処理
        __, img = cv2.threshold(img, 200, 255, cv2.THRESH_BINARY)
        cv2.imwrite(self.abs_directory + "/img2_th.png", img)

        # モルフォロジー閉処理
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (11, 11))
        img = cv2.morphologyEx(img, cv2.MORPH_CLOSE, kernel)
        cv2.imwrite(self.abs_directory + "/img2.png", img)

        # 輪郭抽出
        contours, hierarchy = cv2.findContours(img, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)

        # 輪郭が1つも見つからない場合
        if contours is None or len(contours) == 0:
            print("輪郭が見つかりませんでした")
            return place_angle_info

        # all_points = np.vstack(contours)

        # ロボットでピックするワークの検出
        for i, cnt in enumerate(contours):
            area = cv2.contourArea(cnt)

            # 最小外接円（中心座標と半径）
            (circle_x, circle_y), radius = cv2.minEnclosingCircle(cnt)
            # print("area, radius", area, radius)

            # 最小四角形
            # rect = cv2.minAreaRect(all_points) # 白の数なので、飛び飛びだと小さい
            rect = cv2.minAreaRect(cnt)

            (cx, cy), (w, h), angle_pre = rect
            cx, cy, w, h = map(int, (cx, cy, w, h))

            if (600 < radius < 1200) and (150000 < area < 300000): # プランジャ2
            # if (500 < radius < 1300) and (100000 < area < 400000): # プランジャ2

                # ワークが検出された際、１に設定
                found_parts = 1
                print("found_parts = ", found_parts)


                box = cv2.boxPoints(rect)
                box = np.int0(box)
                coordinate2, coordinate1, x_box_mid, y_box_mid, x_mid2, y_mid2,  = find_length_box(box)
                angle = find_angle(coordinate1)
                # print("angle", angle)

                # cv2.drawContours(img_result, [box], 0, (0, 255, 0), 2)
                cv2.circle(img_result, (int(cx), int(cy)), int(10), [0, 0, 255], -1)

                # 部品の部分輪郭を探す
                for j, cnt2 in enumerate(contours):
                    area2 = cv2.contourArea(cnt2)

                    # 最小外接円（中心座標と半径）
                    (circle_x2, circle_y2), radius2 = cv2.minEnclosingCircle(cnt2)
        
                    if (350 < radius2 < 550)and (60000 < area2 < 100000): # プランジャ2
                        found_head = 1
                        print("found_head = ", found_head)

                        # 重心を計算
                        M = cv2.moments(cnt2)
                        if M["m00"] != 0:  # 面積が 0 でないなら
                            gx2 = int(M["m10"] / M["m00"])
                            gy2 = int(M["m01"] / M["m00"])
                        else:
                            gx2, gy2 = 0, 0  # 0除算防止

                        # cv2.circle(img_result, (int(circle_x2), int(circle_y2)), int(10), [255, 0, 0], -1)
                        cv2.circle(img_result, (int(gx2), int(gy2)), int(10), [255, 0, 0], -1)
                        cv2.drawContours(img_result, [cnt2], 0, (0, 255, 0), 5)
                        # angle2 = np.degrees(np.arctan2(((-1) * (cy - gy2)),(cx - gx2)))
                        angle2 = np.degrees(np.arctan2(((-1) * (gy2 - cy)),(gx2 - cx)))

                        # 矢印を描画（赤または任意色で）
                        cv2.arrowedLine(
                            img_result,
                            (int(cx), int(cy)),
                            (int(circle_x2), int(circle_y2)),
                            color=(200, 200, 0),
                            thickness=5,
                            tipLength=0.1  # 矢印の先の割合
                        )
                        # ロボットに送る情報
                        # XY情報も送るが、配置先が固定のため必要ない
                        # place_angle_info = [(cx-center_x), (cy-center_y), angle2, found_head, feeder_flag]
                        place_angle_info = [0, 0, angle2, found_head, feeder_flag]

                        break
                break

        print("place_angle_info: " + str(place_angle_info))

        # UIに結果画像を出力
        # img_result = cv2.resize(img_result, (940, 940))
        img_result = cv2.resize(img_result, (930, 620))
        # --- 文字描画 ---
        if(found_parts == 1) and (found_head == 1):
            # cv2.putText(img_result, "Result: found", (10, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "area:" + str(int(area)), (10, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "radius:" + str(int(radius)), (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "size:(" + str(w) + " x " + str(h) + ")", (10, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            # cv2.putText(img_result, "angle:" + str(int(angle)), (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)

            cv2.putText(img_result, "area2:" + str(int(area2)), (10, 105), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "radius2:" + str(int(radius2)), (10, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "angle:" + str(int(angle2)), (10, 135), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)

        else: #(found_parts == 0)など
            cv2.putText(img_result, "Result: not found", (10, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)

        cv2.imwrite(self.abs_directory + "/result2.png", img_result)

        self.photo_cam2 = ImageTk.PhotoImage(image=Image.fromarray(img_result))
        self.canvas_image_cam2.create_image(0, 0, image=self.photo_cam2, anchor=NW)

        return place_angle_info

    def get_barrel_place_angle(self): # バレル
        """
        カメラ２用：ワークの角度算出
        """
        # 置き位置計算用のリストを初期化
        place_angle_info = [0]

        # カメラの中心座標
        center_x = 1536
        center_y = 1024

        # ロボットへ送信する値の初期化
        cx = 0
        cy = 0
        angle = 0
        found_parts = 0
        feeder_flag = 0

        barrel_shape = 0

        # ロボットへ送信するリストの初期化
        place_angle_info = [cx, cy, angle, found_parts, feeder_flag]

        # カメラ２の画像取得
        img = self.camera2.get_img()

        # 結果画像の作成
        img_result = img.copy()
        img_result = cv2.cvtColor(img, cv2.COLOR_GRAY2RGB)

        # ガウシアン処理
        # img = cv2.GaussianBlur(img, (15, 15), 0)
        img = cv2.GaussianBlur(img, (9, 9), 0)

        # メディアン処理
        # img = cv2.medianBlur(img, 5)

        # ２値化処理
        __, img = cv2.threshold(img, 210, 255, cv2.THRESH_BINARY)

        # モルフォロジー閉処理
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        img = cv2.morphologyEx(img, cv2.MORPH_OPEN, kernel)
        cv2.imwrite(self.abs_directory + "/img2.png", img)

        # 輪郭抽出
        contours, hierarchy = cv2.findContours(img, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)

        # ロボットでピックするワークの検出
        for i, cnt in enumerate(contours):
            area = cv2.contourArea(cnt)
            # 最小外接円（中心座標と半径）
            (circle_x, circle_y), radius = cv2.minEnclosingCircle(cnt)
            # print("area, radius", area, radius)

            # 最小四角形
            rect = cv2.minAreaRect(cnt)
            
            (cx, cy), (w, h), angle = rect
            cx, cy, w, h = map(int, (cx, cy, w, h))

            if 200 < cx < 1850 and 200 < cy < 1850: # 検出した輪郭が隅っこにいない

                # ワークに合わせて変更。面積かも
                if 30000 < area < 200000: # バレル
                    # print("cx, cy, w, h",cx, cy, w, h)
                    long_side = max(w, h)
                    short_side = min(w, h)

                    # ワークが検出された際、１に設定
                    found_parts = 1

                    box = cv2.boxPoints(rect)
                    box = np.int0(box)
                    coordinate2, coordinate1, x_box_mid, y_box_mid, x_mid2, y_mid2,  = find_length_box(box)
                    angle = find_angle(coordinate1)
                    print("angle", angle)

                    # 四角形の短辺が長い→カメラから右に丸側が見えている→向きが逆
                    if(125 < short_side < 300):
                        barrel_shape = 1
                        if (angle < 0):
                            angle = angle + 180
                        elif (angle > 0):
                            angle = angle - 180

                    # 四角形の短辺が短い→カメラから右に角側が見えている→向きが正
                    # 角度は計算の必要がない
                    elif(30 < short_side < 125):
                        barrel_shape = 2
                    
                    # 形状が四角か丸かで情報を送り分ける？
                    # barrel_shape = 0の時は
                    if(barrel_shape != 0):
                        # place_angle_info = [(cx-center_x), (cy-center_y), angle, found_parts, feeder_flag]
                        place_angle_info = [0, 0, angle, barrel_shape, feeder_flag]
                        
                    if(barrel_shape == 0):
                        place_angle_info = [0, 0, 0, barrel_shape, feeder_flag]


                    cv2.drawContours(img_result, [box], 0, (0, 255, 0), 3)
                    cv2.circle(img_result, (int(cx), int(cy)), int(10), [0, 0, 255], -1)
                    break

        # # ---デバッグ時無条件で通す---
        # barrel_shape = 1
        # place_angle_info = [0, 0, 0, barrel_shape, feeder_flag]
        # # ---デバッグ時無条件で通す---
        print("place_angle_info: " + str(place_angle_info))

        # UIに結果画像を出力
        # img_result = cv2.resize(img_result, (940, 940))
        img_result = cv2.resize(img_result, (930, 620))
        # --- 文字描画 ---
        if(found_parts == 0) or (barrel_shape == 0):
            cv2.putText(img_result, "Result: not found", (10, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)

        if(found_parts == 1) and (barrel_shape != 0):
            cv2.putText(img_result, "area:" + str(int(area)), (10, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "radius:" + str(int(radius)), (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "(" + str(w) + " x " + str(h) + ")", (10, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(img_result, "angle:" + str(int(angle)), (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            if(barrel_shape == 1):
                cv2.putText(img_result, "shape: ball", (10, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            if(barrel_shape == 2):
                cv2.putText(img_result, "shape: square", (10, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)

        cv2.imwrite(self.abs_directory + "/result2.png", img_result)

        self.photo_cam2 = ImageTk.PhotoImage(image=Image.fromarray(img_result))
        self.canvas_image_cam2.create_image(0, 0, image=self.photo_cam2, anchor=NW)

        # ワークがなくてやり直しにならないよう代入しておく
        # place_angle_info = [-126, -9, -7.773892149870671, 1, 0]

        return place_angle_info


    def start_operation(self):
        """
        ロボット動作開始関数 並列で動作する
        """
        while True:
            print("wait arduino")
            arduino_msg = receive_from_arduino(self.ser)
            self.image_callback(arduino_msg[0])

            # # 一時確認用
            # pick_position_info = self.get_pick_position() # カメラ1

            # parts_flag = self.parts_flag.get()

            # if(parts_flag == "barrel"):
            #     place_angle_info = self.get_barrel_place_angle() # カメラ2

            # elif(parts_flag == "plunger1"):
            #     place_angle_info = self.get_plunger1_place_angle() # カメラ2

            # elif(parts_flag == "spring"):
            #     place_angle_info = self.get_spring_place_angle() # カメラ2

            # elif(parts_flag == "plunger2"):
            #     place_angle_info = self.get_plunger2_place_angle() # カメラ2
            # else:
            #     pass


    def image_callback(self, mode_num):
        """
        Arduinoからのメッセージを受信し、画像処理を行い、ロボットに座標情報を送信する
        """
        pick_position_info = [] 
        send_list = []

        # 原点復帰
        if mode_num == "1":
            send_to_arduino(self.ser, "55")

        # カメラ1（arduinoからのピック座標要求）
        elif mode_num == "2":
            # if(parts_flag != " "):
            parts_flag = self.parts_flag.get()
            if(parts_flag == "barrel"):
                pick_position_info = self.get_barrel_pick_position()
            if(parts_flag == "plunger1"):
                pick_position_info = self.get_plunger1_pick_position()
            if(parts_flag == "spring"):
                pick_position_info = self.get_spring_pick_position()
            if(parts_flag == "plunger2"):
                pick_position_info = self.get_plunger2_pick_position()
            else:
                print("個品の種類を選択してください")

            # 個品が見つからなかった場合、モーターを動かしてもう１回
            if(pick_position_info[3] == 0):
                morotr_select = self.mortor_count % 4 # 余り

                if(self.mortor_count >= self.mortor_count_limit):
                    print("上限到達。作業者入力待ち")

                    # 入力待ち
                    wait_img = cv2.imread("/home/hirose/kunohe/img/sleep_cat.jpg")
                    cv2.imshow("sleep_cat", wait_img)
                    cv2.waitKey(0)
                    cv2.destroyWindow("sleep_cat")
                    
                    self.mortor_count =  0
                    self.after(2200, lambda: self.image_callback("2"))
                    # return  # ここで止める

                elif(morotr_select == 0) or (morotr_select == 1):
                    print("モーター1動作")
                    self.run_motor1()
                    self.mortor_count +=  1
                    # return
                    self.after(3000, lambda: self.image_callback("2"))

                else:
                    print("モーター2動作")
                    self.run_motor2()
                    self.mortor_count +=  1
                    # return
                    self.after(3000, lambda: self.image_callback("2"))

            # ワークを検出できた
            if(pick_position_info[3] != 0):
                self.mortor_count =  0

                send_list = self.robot_pulse_cvt(pick_position_info)
                send_to_arduino(self.ser, send_list)

        # # カメラ2の動作
        # elif mode_num == "3":
        #     send_list = self.get_place_angle()
        #     send_to_arduino(self.ser, send_list)

        # カメラ2の動作
        # arduino側 if((robot_step == 16)&&(f_camera == 1))のタイミング
        elif mode_num == "3":
            # 前回はここでOK/NGだけ送信。パルス変換を使っていなかった
            # 今回は下からワーク撮像して角度を計算。arduinoに送る

            parts_flag = self.parts_flag.get()

            if(parts_flag == "barrel"):
                place_position_info  = self.get_barrel_place_angle() # カメラ2
            elif(parts_flag == "plunger1"):
                place_position_info  = self.get_plunger1_place_angle() # カメラ2
            elif(parts_flag == "spring"):
                place_position_info  = self.get_spring_place_angle() # カメラ2
            elif(parts_flag == "plunger2"):
                place_position_info  = self.get_plunger2_place_angle() # カメラ2
            else:
                print("個品の種類を選択してください")

            send_list = self.robot_pulse_cvt_camera2(place_position_info)
            send_to_arduino(self.ser, send_list)

        # 置き位置を通信した時点でカウント数保存
        self.save_counts_to_json()

    def robot_tip_cvt(self, buf_x, buf_y, buf_a):
        """
        ロボットとカメラの位置あわせを実行
        """
        buf_a += 90 # +90°補正(カメラが横向きに設置されているため)
        buf_a = buf_a % 360 # 0〜360°に正規化（割った余りを数値とする）

        angle_tip = buf_a * np.pi / 180
        x_tip = (self.CAMERA01_ROBOT_TEACH_X + ((buf_x - self.CAMERA01_CENTER_FIND_X) * self.CAMERA01_PIXEL))
        y_tip = (self.CAMERA01_ROBOT_TEACH_Y - ((buf_y - self.CAMERA01_CENTER_FIND_Y) * self.CAMERA01_PIXEL))

        return x_tip, y_tip, angle_tip


    def robot_pulse_cvt(self, pick_position_info):
        """
        位置情報(px)をロボット用にパルス変換
        """

        send_list = []
        zero_check_mode2 = pick_position_info[3]
        parts_selected = pick_position_info[5]

        if zero_check_mode2 == 1:
            for i in range(0, 1):
                buf_x = pick_position_info[0]
                buf_y = pick_position_info[1]
                buf_a = pick_position_info[2]
                f_feeder = pick_position_info[4]

                stepsPerRevolution = 20000
                stepsPerRevolution_m3 = 8000

                l_arm1 = 100
                l_arm2 = 90
                l_arm3 = 0

                # ロボットとカメラの位置あわせ
                x_tip, y_tip, angle_tip = self.robot_tip_cvt(buf_x, buf_y, buf_a)

                x_dash = x_tip - l_arm3*np.cos(angle_tip)
                y_dash = y_tip - l_arm3*np.sin(angle_tip)
                q_arm1_buf = np.arccos((l_arm1**2 + x_dash**2 + y_dash**2 - l_arm2**2)/(2*l_arm1*np.sqrt(x_dash**2 + y_dash**2)))
                q_arm2_buf = np.arccos((l_arm1**2 + l_arm2**2 - x_dash**2 - y_dash**2)/(2*l_arm1*l_arm2))

                # 2軸(第1アーム)モーター角度B
                if x_dash == 0:
                    if y_dash > 0:
                        q_arm1_b = np.pi/2 + q_arm1_buf
                    else:
                        q_arm1_b = -np.pi/2 + q_arm1_buf

                else:
                    if x_dash > 0:
                        q_arm1_b = np.arctan(y_dash/x_dash) + q_arm1_buf
                    else:
                        if y_dash > 0:
                            q_arm1_b = np.pi + np.arctan(y_dash/x_dash) + q_arm1_buf
                        else:
                            q_arm1_b = -np.pi + np.arctan(y_dash/x_dash) + q_arm1_buf

                # 3軸(第2アーム)モーター角度B
                q_arm2_b = -(np.pi - q_arm2_buf)
                # 4軸(回転軸)モーター角度B
                q_arm3_b = angle_tip - q_arm1_b - q_arm2_b

                if ((1.95 > q_arm1_b > -1.95)
                    and (2.1 > q_arm2_b > -2.1)
                    and (6.0 > q_arm3_b > -6.0)
                    ):
                    position_m1 = (int)(q_arm1_b*stepsPerRevolution/(2*np.pi))
                    position_m2 = (int)(q_arm2_b*stepsPerRevolution/(2*np.pi))
                    position_m3 = (int)(q_arm3_b*stepsPerRevolution_m3/(2*np.pi))
                    send_list.append([2, position_m1, position_m2, position_m3, f_feeder, parts_selected])

                    # 個品吸着時の例
                    # position_m1 = 5895;
                    # position_m2 = -5558;
                    # position_m3 = -178;
                    # positions[1] = -pick_list[1] = -5895;
                    # positions[2] = pick_list[2] = - 5558;
                    # positions[3] = -pick_list[3] = 178;
                else:
                    # 捨てモード
                    # 検証時　個品皿位置に戻す
                    # position_m1 = 5895 # 仮試作時
                    # position_m2 = -5558
                    # position_m3 = 0

                    position_m1 = 5595
                    position_m2 = -5158
                    position_m3 = 0
                    send_list.append([0, position_m1, position_m2, position_m3, 0, parts_selected])

            send_list = list(itertools.chain.from_iterable(send_list))
            send_list = ",".join(map(str, send_list))

            print("pick_list")
            print(send_list)
            
            print("-------------------------------------------")

        # ワークが見つからなかった時
        else:
            position_m1 = 2200
            position_m2 = -6000
            position_m3 = 1522
            send_list.append([0, position_m1, position_m2, position_m3, 0, parts_selected])

            send_list = list(itertools.chain.from_iterable(send_list))
            send_list = ",".join(map(str, send_list))

            print("pick_list Work not found")
            print(send_list)

        return send_list



    # カウント、配置の行列計算
    # カメラ２で個品が見つからなかった場合（吸着失敗）、この処理は行われない
    def robot_tip_cvt_place(self, buf_x, buf_y, buf_a):
        """
        ロボットとカメラの位置あわせを実行
        """
        # angle_tip = buf_a * np.pi / 180
        angle_tip = (buf_a) * (-1) * np.pi / 180
        """
        part_name   : 'barrel', 'plunger1', 'spring', 'plunger2'
        place_count : 0始まり（0〜99）
        """

        # # 終了時はエラーを出すのではなく、完了のポップアップでいい
        # if place_count >= self.ARRANGE_ROW_NUM * self.ARRANGE_COLUMN_NUM:
        #     raise ValueError("配置数が100を超えています")

        # カウント更新
        parts_flag = self.parts_flag.get()

        if(parts_flag == "barrel"):
            count = self.barrel_place_count
        if(parts_flag == "plunger1"):
            count = self.plunger1_place_count
        if(parts_flag == "spring"):
            count = self.spring_place_count
        if(parts_flag == "plunger2"):
            count = self.plunger2_place_count

        # 行・列を計算
        column = count % self.ARRANGE_COLUMN_NUM # %は余り
        row = count // self.ARRANGE_COLUMN_NUM # //は商

        # 座標計算
        # 左に並べていく = Y軸マイナス（列方向）
        # 奥に並べていく = X軸マイナス（行方向）
        x_tip = self.INI_X - row * self.ARRANGE_ROW_PITCH
        y_tip = self.INI_Y + self.PART_Y_OFFSET[parts_flag] - column * self.ARRANGE_COLUMN_PITCH

        # カウント更新
        parts_flag = self.parts_flag.get()

        if(parts_flag == "barrel"):
            self.barrel_place_count += 1
            self.barrel_count_var.set(self.barrel_place_count)

        if(parts_flag == "plunger1"):
            self.plunger1_place_count += 1
            self.plunger1_count_var.set(self.plunger1_place_count)

        if(parts_flag == "spring"):
            self.spring_place_count += 1
            self.spring_count_var.set(self.spring_place_count)

        if(parts_flag == "plunger2"):
            self.plunger2_place_count += 1
            self.plunger2_count_var.set(self.plunger2_place_count)


        return x_tip, y_tip, angle_tip

    # カメラ２撮影時
    # arduinoに個品角度と、個品を置く座標を渡しておく
    def robot_pulse_cvt_camera2(self, place_position_info):
        """
        位置情報(px)をロボット用にパルス変換
        """
        send_list = []

        # バレル：[X,Y,角度,barrel_shape(0~2)]
        # send_list.append(place_position_info)

        # 座標情報があるか確認
        zero_check_mode2 = place_position_info[3]
        if (zero_check_mode2 == 1) or (zero_check_mode2 == 2):

            for i in range(0, 1):
                buf_x = place_position_info[0]
                buf_y = place_position_info[1]
                buf_a = place_position_info[2]
                f_feeder = place_position_info[4] # フィーダーを動かすフラグ

                stepsPerRevolution = 20000
                stepsPerRevolution_m3 = 8000

                l_arm1 = 100
                l_arm2 = 90
                l_arm3 = 0

                # ロボット位置計算
                x_tip, y_tip, angle_tip = self.robot_tip_cvt_place(buf_x, buf_y, buf_a)
                # x_tip = 70.0
                # y_tip = -120.0　など固定値に配置される

                x_dash = x_tip - l_arm3*np.cos(angle_tip)
                y_dash = y_tip - l_arm3*np.sin(angle_tip)
                q_arm1_buf = np.arccos((l_arm1**2 + x_dash**2 + y_dash**2 - l_arm2**2)/(2*l_arm1*np.sqrt(x_dash**2 + y_dash**2)))
                q_arm2_buf = np.arccos((l_arm1**2 + l_arm2**2 - x_dash**2 - y_dash**2)/(2*l_arm1*l_arm2))


                # 2軸(第1アーム)モーター角度B
                if x_dash == 0:
                    if y_dash > 0:
                        q_arm1_b = np.pi/2 + q_arm1_buf
                    else:
                        q_arm1_b = -np.pi/2 + q_arm1_buf

                else:
                    if x_dash > 0:
                        q_arm1_b = np.arctan(y_dash/x_dash) + q_arm1_buf
                    else:
                        if y_dash > 0:
                            q_arm1_b = np.pi + np.arctan(y_dash/x_dash) + q_arm1_buf
                        else:
                            q_arm1_b = -np.pi + np.arctan(y_dash/x_dash) + q_arm1_buf

                # 3軸(第2アーム)モーター角度B
                q_arm2_b = -(np.pi - q_arm2_buf)
                # 4軸(回転軸)モーター角度B
                q_arm3_b = angle_tip - q_arm1_b - q_arm2_b

                if ((1.95 > q_arm1_b > -1.95)
                    and (2.1 > q_arm2_b > -2.1)
                    and (6.0 > q_arm3_b > -6.0)
                    ):
                    position_m1 = (int)(q_arm1_b*stepsPerRevolution/(2*np.pi))
                    position_m2 = (int)(q_arm2_b*stepsPerRevolution/(2*np.pi))
                    position_m3 = (int)(q_arm3_b*stepsPerRevolution_m3/(2*np.pi))
                    send_list.append([2, position_m1, position_m2, position_m3, f_feeder])

                    # デバッグ確認時
                    # Arduinoへ送信したもの2,-1081,-4787,2347,0
                    
                    # Arduinoへ送信したもの2,-51,-5552,2241,0
                    # 合っているか？

                    # position_m1 = -1081;
                    # position_m2 = -4787;
                    # position_m3 = 2347;
                    # positions[1] = -pick_list[1] = 1081;
                    # positions[2] = pick_list[2] = -4787;
                    # positions[3] = -pick_list[3] = -2347;

                else:
                    #アームで届かない範囲
                    # 捨てモード
                    # position_m1 = 2200
                    # position_m2 = -6000
                    # position_m3 = 1522

                    # 検証時　個品皿位置に戻す
                    position_m1 = 5595
                    position_m2 = -5158
                    position_m3 = 0
                    send_list.append([0, position_m1, position_m2, position_m3, 0])

            send_list = list(itertools.chain.from_iterable(send_list))
            send_list = ",".join(map(str, send_list))

            print("place_list")
            print(send_list)
            
            print("-------------------------------------------")

        else:
            # ワークが見つかっていなければ原点位置に戻す
            # もしくは個品皿に戻したほうがいい
            # 振動させて、
            # send_list[0]つまりarduino側place_list[0] == 0のとき 
            # robot_step == 9 に戻させるシステムが必要かも
            # position_m1 = 0
            # position_m2 = 0
            # position_m3 = 0

            # 検証時　個品皿位置に戻す
            position_m1 = 5895
            position_m2 = -5558
            position_m3 = 0

            send_list.append([0, position_m1, position_m2, position_m3, 0])

            # リストを1列の配列にする＋文字列に変換
            send_list = list(itertools.chain.from_iterable(send_list))
            send_list = ",".join(map(str, send_list))

            print("pick_list Work not found")
            print(send_list)

        return send_list

if __name__ == '__main__':
    root = Tk()
    app = Kunohe_App(root)
    root.mainloop()
