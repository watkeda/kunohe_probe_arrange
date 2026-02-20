import math
import numpy as np
import cv2
from operator import itemgetter


def find_midpoint(x1, y1, x2, y2):
    """
    2点間の中点を計算
    """
    return float((x1 + x2) / 2), float((y1 + y2) / 2)


def find_length(x_ori, y_ori, x_tar, y_tar):
    """
    2点間の距離を計算
    """
    delta_x = x_ori - x_tar
    delta_y = y_ori - y_tar
    return math.sqrt((delta_x ** 2) + (delta_y ** 2))


def find_length_box(box):
    """
    輪郭を囲う最小矩形の中で最も遠い2点と2番目に遠い2点の中点を求める
    """
    ori_x, ori_y = box[0][0], box[0][1]
    coordinate_list = []

    for x, y in box:
        delta_x = ori_x - x
        delta_y = ori_y - y
        length = math.sqrt((delta_x ** 2) + (delta_y ** 2))
        coordinate_list.append([(ori_x, ori_y), (x, y), length])

    coordinate_list = sorted(coordinate_list, key=itemgetter(2))

    x1, y1 = coordinate_list[3][0]
    x2, y2 = coordinate_list[3][1]
    x_mid1, y_mid1 = find_midpoint(x1, y1, x2, y2)

    x1, y1 = coordinate_list[2][0]
    x2, y2 = coordinate_list[2][1]
    x_mid2, y_mid2 = find_midpoint(x1, y1, x2, y2)

    return coordinate_list[1], coordinate_list[2], x_mid1, y_mid1, x_mid2, y_mid2


def find_terminal_angle(coordinate, x, y, x_box_mid, y_box_mid):
    """
    原点(x_box_mid, y_box_mid)から点(x, y)の角度を算出（端子の角度）
    """
    delta_x = x - x_box_mid
    delta_y = -1 * y + y_box_mid
    radian = math.atan2(delta_y, delta_x)
    return math.degrees(radian)


def find_angle(coordinate):
    """
    線分の傾きの角度を計算
    """
    px = coordinate[1][0] - coordinate[0][0]
    py = -1 * (coordinate[1][1] - coordinate[0][1])
    radian = math.atan2(py, px)
    return math.degrees(radian)


def filter(img, g_flag, m_flag, g, m):
    """
    ノイズ除去（ガウシアン/メディアンフィルター）
    """
    img_filtered = img.copy()
    if g_flag == 1:
        img_filtered = cv2.GaussianBlur(img_filtered, (g, g), 0)
    if m_flag == 1:
        img_filtered = cv2.medianBlur(img_filtered, m)
    return img_filtered


def circle_level_calc(cnt, area):
    """
    円形度を計算（1.0に近いほど円に近い）
    """
    perimeter = cv2.arcLength(cnt, True)
    return 4.0 * np.pi * area / (perimeter * perimeter)


def get_coords(x, y, angle, imwidth, imheight):
    """
    画像中心から角度に基づく2直線の端点を求める
    """
    x1_length = (x - imwidth) / math.cos(angle)
    y1_length = (y - imheight) / math.sin(angle)
    length = max(abs(x1_length), abs(y1_length))
    endx1 = x + length * math.cos(math.radians(angle))
    endy1 = y + length * math.sin(math.radians(angle))

    x2_length = (x - imwidth) / math.cos(angle + 180)
    y2_length = (y - imheight) / math.sin(angle + 180)
    length = max(abs(x2_length), abs(y2_length))
    endx2 = x + length * math.cos(math.radians(angle + 180))
    endy2 = y + length * math.sin(math.radians(angle + 180))

    return int(endx1), int(endy1), int(endx2), int(endy2)