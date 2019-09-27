# 系統架構

前面[自駕車介紹](自駕車簡介)提到我們可以簡單區分出自駕車的系統為
- 感測器：物件偵測
- 決策相關：故障檢測、路徑規劃
- 車體控制：自動控制、操作轉換系統

雖然當初設計的時候沒特地尊崇甚麼準則，但從TrendAI Car的系統中可以約略看出相同的架構。Sample bot包含四套系統"Car, PID, Image Processor, Auto Drive"；功能包含"號誌偵測、障礙物偵測、行進方向偵測"。
我們將系統與功能對照自駕車的已知架構做分類：
- 感測器：號誌偵測、障礙物偵測、行進方向偵測、ImageProcessor、Car
- 決策系統：AutoDrive
- 車體控制：PID、Car

![](images/introduction/structure.png)

### PID

負責PID的運算，更新，相關的邏輯。本次的範例程式中沒有大量地使用，但PID可以依據不同的情境來做調整，如PID的教學中提到不同的參數對於狀態的穩定有不同的效果，在模擬器的環境中，單線道與雙線道的轉彎曲度不同，競速時就可以透過PID的調整來達到更好駕駛的效果。    
  
我們比賽的時候就一直針對不同的情況操作PID，如不同種類的彎道、是否接近岔路、障礙物等等。  

本篇教學著重影像處理，如果有興趣深入研究可以網路上找找動力學研究。PID自成一們學問，無法在此著墨太多。

### ImageProcessor

負責處理所有影像相關的邏輯。 例如測試畫面顯示、色彩的正規化、影像畫面裁切、線段尋找。  
因為是透過影像計算方向盤角度，因此角度計算的功能也被包含在這個物件內(find_steering_angel_by_line, find_steering_angel_by_color)。

### Car

負責處理模擬器與控制器的介面，將模擬器的資料轉給處理腳色。

### AutoDrive

相對其他物件處理單元型的工作，autoDrive負責整合，像是串接影像與方向盤角度、何時該剎車、何時該倒車，甚至看到岔路多久要轉方向盤等等各種狀況的邏輯。AutoDrive處理完資料後會將油門跟方向盤角度轉給Car去回給模擬器。

# 程式碼說明

本段會解說sample_bot.py內的程式碼。這份是模擬器用的自架程式，和最後實體車得程式碼雷同。

首先，需要的元件包含
```python
from time import time
from PIL  import Image  # 影像處理
from io   import BytesIO

import os
import cv2  # 影像處理
import math # 數學處理
import numpy as np  # 數學處理
import base64 # 數學處理
import logging
```

接下來先看class PID，每一個PID物件會儲存計算PID所需要的參數，包含Kp,Ki,Kd,當前值等。
```python
class PID:
    def __init__(self, Kp, Ki, Kd, max_integral, min_interval = 0.001, set_point = 0.0, last_time = None):
        self._Kp           = Kp
        self._Ki           = Ki
        self._Kd           = Kd
        self._min_interval = min_interval
        self._max_integral = max_integral

        self._set_point    = set_point
        self._last_time    = last_time if last_time is not None else time()
        self._p_value      = 0.0
        self._i_value      = 0.0
        self._d_value      = 0.0
        self._d_time       = 0.0
        self._d_error      = 0.0
        self._last_error   = 0.0
        self._output       = 0.0
```

PID內的update 會包含每個參數的計算方式  
輸出 = Kp*當前誤差(p) + Ki*過去累積誤差(i) + Kd*未來誤差(d)
```python
    def update(self, cur_value, cur_time = None):
        if cur_time is None:
            cur_time = time()

        error   = self._set_point - cur_value
        d_time  = cur_time - self._last_time
        d_error = error - self._last_error

        if d_time >= self._min_interval:
            self._p_value   = error
            self._i_value   = min(max(error * d_time, -self._max_integral), self._max_integral)
            self._d_value   = d_error / d_time if d_time > 0 else 0.0
            self._output    = self._p_value * self._Kp + self._i_value * self._Ki + self._d_value * self._Kd

            self._d_time     = d_time
            self._d_error    = d_error
            self._last_time  = cur_time
            self._last_error = error

        return self._output
```

接下來看影像處理的部分，相關的程式碼封裝在物件ImageProcessor內。首先是測試用到的影像顯示跟儲存。
```python
class ImageProcessor(object):
    # for debugging, pop up a windows and shows current image
    @staticmethod
    def show_image(img, name = "image", scale = 1.0):
        if scale and scale != 1.0:
            img = cv2.resize(img, newsize, interpolation=cv2.INTER_CUBIC) 

        cv2.namedWindow(name, cv2.WINDOW_AUTOSIZE)
        cv2.imshow(name, img)
        cv2.waitKey(1)

    # for debugging, store current image into a JPG file.
    @staticmethod
    def save_image(folder, img, prefix = "img", suffix = ""):
        from datetime import datetime
        filename = "%s-%s%s.jpg" % (prefix, datetime.now().strftime('%Y%m%d-%H%M%S-%f'), suffix)
        cv2.imwrite(os.path.join(folder, filename), img, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
```

因為方向盤角度是從影像上的資料計算而來，所以這個物件內也包含角度計算。
```python
    # calculation between Degree and radius (半徑 角度)
    @staticmethod
    def rad2deg(radius):
        return radius / np.pi * 180.0

    # calculation between Degree and radius (半徑 角度)
    @staticmethod
    def deg2rad(degree):
        return degree / 180.0 * np.pi
```

當一張影像進來，為了方便後面使用我們會先對這張影像做一系列的修改來降低雜訊與光線干擾，這些前置行為稱作**前處理**。

影像的前處理首先要注意每個image package( PIL, opencv等)對影像的RGB儲存的方式可能會有差異，如RGB, BGR這種順序上的不同，在不同的package間操作影像時要記得做轉換。 
```python
 # 調整影像RGB  BGR的順序
    @staticmethod
    def bgr2rgb(img):
        return cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
```

前處理也包含影像的亮度彩度調整，將影響轉成灰階來表示亮度，針對當前畫面上的亮度做正規化，正規化後的值會比較方便做罰值的選擇。
```python
    # 範例
    # x=np.array([1,2,3,5,6,7,8,9])
    # np.clip(x,3,8)
    # Out[88]:
    # array([3, 3, 3, 5, 6, 7, 8, 8])

    # 正規亮度
    @staticmethod
    def _normalize_brightness(img):
        maximum = img.max()
        if maximum == 0:
            return img
        adjustment = min(255.0/img.max(), 3.0)
        normalized = np.clip(img * adjustment, 0, 255)
        normalized = np.array(normalized, dtype=np.uint8)
        return normalized
```
  
影像資料會有色彩差異，如果沒有轉到HSV色彩空間，對於RGB可以透過濾波器的作法將顏色一致，即可避免一些光影變化的問題，但效果有限。在這個做法內除了處理三原色外，也將黃色轉為黑色。
```python
    # 將影像中的彩度調高，紅色系變鮮紅色、綠色變鮮綠色等。
    @staticmethod
    def _flatten_rgb(img):
        r, g, b = cv2.split(img)
        r_filter = (r == np.maximum(np.maximum(r, g), b)) & (r >= 120) & (g < 150) & (b < 150)
        g_filter = (g == np.maximum(np.maximum(r, g), b)) & (g >= 120) & (r < 150) & (b < 150)
        b_filter = (b == np.maximum(np.maximum(r, g), b)) & (b >= 120) & (r < 150) & (g < 150)

        # 建立黃色filter並給予特定值，使在不干擾RGB的情況下將黃色區塊塗黑
        y_filter = ((r >= 128) & (g >= 128) & (b < 100))
        r[y_filter], g[y_filter] = 255, 255
        b[np.invert(y_filter)] = 0

        b[b_filter], b[np.invert(b_filter)] = 255, 0
        r[r_filter], r[np.invert(r_filter)] = 255, 0
        g[g_filter], g[np.invert(g_filter)] = 255, 0

        flattened = cv2.merge((r, g, b))
        return flattened
```

影像裁切，切下半張~
```python
    # 裁切下半張影像
    @staticmethod
    def _crop_image(img):
        bottom_half_ratios = (0.6, 0.8)
        bottom_half_slice  = slice(*(int(x * img.shape[0]) for x in bottom_half_ratios))
        bottom_half        = img[bottom_half_slice, :, :]
        return bottom_half
```

我們將這些前處理的行為放在同一個函式內，讓其他人方便使用。
```python
# 影像前處理，所有想要前處理的動作都放這邊。
    @staticmethod
    def preprocess(img):
        img = ImageProcessor._crop_image(img)
        #img = ImageProcessor._normalize_brightness(img)
        img = ImageProcessor._flatten_rgb(img)
        return img
```

前面都是介紹影像的基本處理，跟車子這個主題無關，接下來我們介紹"為了車子"所需要操作的行為。

首先，自駕車必須知道車道在哪，這邊有兩派做法可以選擇。  
**方法一: 尋找線段，跟著線段走**  
車道是直線，我們可以"尋找線段"。用opencv內建的方法(請到[濾波器](https://github.com/TrendMicro-Volunteer-Club/formula-trend-toi/wiki/%E6%BF%BE%E6%B3%A2%E5%99%A8)跟[霍夫轉換](https://github.com/TrendMicro-Volunteer-Club/formula-trend-toi/wiki/%E9%9C%8D%E5%A4%AB%E8%BD%89%E6%8F%9B)閱讀細節)找到線段後跟著線走。

```python
 # 透過GaussianBlur & HoughLines尋找畫面中的線段
    @staticmethod
    def find_lines(img):
        """
        this method return a set of lines data. Each line were build by 2 points, so you will get two (x,y) pairs for each of them.
        """
        return lines
    
    @staticmethod
    def find_steering_angle_by_line(img, last_steering_angle, debug = True):
        """
        calculate the best line to follow.
        """
        return (np.pi/2 - steering_angle)
```

**方法二：透過顏色找到車道**  
這個教學設計可行走的賽道為紅色，可以透過找到紅色的區塊來判定可行走方向。  
1. 找出影像紅色區塊重心
2. 設定車子中心點在影像正下方計算夾角ɵ。
3. 為了避免車子一下子轉太多，且平面影像與實體環境深度有落差，我們利用”遠景”概念，用三倍影像高度與X來取方向盤角度ɸ。

![](images/introduction/find_line_by_color.png)


```python
@staticmethod
    def find_steering_angle_by_color(img, last_steering_angle, debug = True):
        image_height = img.shape[0]
        image_width  = img.shape[1]
        camera_x     = image_width / 2
        img_g        = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        tracks       = [len(x[x > 20]) for x in [img_g]]
        #print tracks
        tracks_seen  = [y for y in tracks if y > 2000]

        if len(tracks_seen) == 0:
            return 0.0

        _target = img_g
        _y, _x = np.where(_target == 76)

        px = np.mean(_x)
        if np.isnan(px):
            return 0.0
        steering_angle = math.atan2(image_height*3, (px - camera_x))

        if debug:
            #draw the steering direction
            r = 60
            x = image_width / 2 + int(r * math.cos(steering_angle))
            y = image_height    - int(r * math.sin(steering_angle))
            cv2.line(img, (image_width / 2, image_height), (x, y), (255, 0, 255), 2)

        return (np.pi/2 - steering_angle) * 2.0
```
Car物件負責和模擬器溝通，模擬器的資料會藉由dashbaord傳入，而Car會將資料取出後，呼叫AutoDrive內的on_dashboard傳送給autodirve。 並且負責透過Control將油門跟方向盤的輸出回給模擬。
```python
class Car(object):
    MAX_STEERING_ANGLE = 40.0


    def __init__(self, control_function):
        self._driver = None
        self._control_function = control_function


    def register(self, driver):
        self._driver = driver


    def on_dashboard(self, dashboard):
        #normalize the units of all parameters
        last_steering_angle = np.pi/2 - float(dashboard["steering_angle"]) / 180.0 * np.pi
        throttle            = float(dashboard["throttle"])
        brake               = float(dashboard["brakes"])
        speed               = float(dashboard["speed"])
        img                 = ImageProcessor.bgr2rgb(np.asarray(Image.open(BytesIO(base64.b64decode(dashboard["image"])))))
        del dashboard["image"]
        print(datetime.now(), dashboard);
        total_time = float(dashboard["time"])
        elapsed    = total_time

        info = {
            "lap"    : int(dashboard["lap"]) if "lap" in dashboard else 0,
            "elapsed": elapsed,
            "status" : int(dashboard["status"]) if "status" in dashboard else 0,
        }
        self._driver.on_dashboard(img, last_steering_angle, speed, throttle, info)


    def control(self, steering_angle, throttle):
        #convert the values with proper units
        steering_angle = min(max(ImageProcessor.rad2deg(steering_angle), -Car.MAX_STEERING_ANGLE), Car.MAX_STEERING_ANGLE)
        self._control_function(steering_angle, throttl
```

AutoDrive物件就是整個程式的核心，包含每個功能元件，如負責串接從模擬器來的資料Car，影像處理的ImageProcessor與速度穩定控制的PID，此物件會負責將資料依序丟給負責的元件，並對應不同的情況做判斷，所有的駕駛邏輯都寫在AutoDrive內，如是否遇到障礙物、是否卡在牆面、走反了需不需要迴轉等。 模擬器的影像會從 on_dashboard送進來(實體車從dashboard拿的到的資訊只有影像，沒有last_steering_angle, throttle)，並傳送最終的方向盤角度與油門回去。

```python
class AutoDrive(object):
    STEERING_PID_Kp             = 0.3
    STEERING_PID_Ki             = 0.01
    STEERING_PID_Kd             = 0.1
    STEERING_PID_max_integral   = 10
    THROTTLE_PID_Kp             = 0.02
    THROTTLE_PID_Ki             = 0.005
    THROTTLE_PID_Kd             = 0.02
    THROTTLE_PID_max_integral   = 0.5
    MAX_STEERING_HISTORY        = 1
    MAX_THROTTLE_HISTORY        = 1
    DEFAULT_SPEED               = 1.2

    debug = False

    def __init__(self, car, record_folder = None):
        self._record_folder    = record_folder
        self._steering_pid     = PID(Kp=self.STEERING_PID_Kp  , Ki=self.STEERING_PID_Ki  , Kd=self.STEERING_PID_Kd  , max_integral=self.STEERING_PID_max_integral  )
        self._throttle_pid     = PID(Kp=self.THROTTLE_PID_Kp  , Ki=self.THROTTLE_PID_Ki  , Kd=self.THROTTLE_PID_Kd  , max_integral=self.THROTTLE_PID_max_integral  )
        self._throttle_pid.assign_set_point(self.DEFAULT_SPEED)
        self._steering_history = []
        self._throttle_history = []
        self._car = car
        self._car.register(self)


    def on_dashboard(self, src_img, last_steering_angle, speed, throttle, info):
        track_img     = ImageProcessor.preprocess(src_img)
        current_angle = ImageProcessor.find_steering_angle_by_color(track_img, last_steering_angle, debug = self.debug)
        #current_angle = ImageProcessor.find_steering_angle_by_line(track_img, last_steering_angle, debug = self.debug)
        steering_angle = self._steering_pid.update(-current_angle)
        throttle       = self._throttle_pid.update(speed)

        if self.debug:
            ImageProcessor.show_image(src_img, "source")
            ImageProcessor.show_image(track_img, "track")
            #logit("steering PID: %0.2f (%0.2f) => %0.2f (%0.2f)" % (current_angle, ImageProcessor.rad2deg(current_angle), steering_angle, ImageProcessor.rad2deg(steering_angle)))
            #logit("throttle PID: %0.4f => %0.4f" % (speed, throttle))
            #logit("info: %s" % repr(info))

        if self._record_folder:
            suffix = "-deg%0.3f" % (ImageProcessor.rad2deg(steering_angle))
            ImageProcessor.save_image(self._record_folder, src_img  , prefix = "cam", suffix = suffix)
            ImageProcessor.save_image(self._record_folder, track_img, prefix = "trk", suffix = suffix)

        #smooth the control signals
        self._steering_history.append(steering_angle)
        self._steering_history = self._steering_history[-self.MAX_STEERING_HISTORY:]
        self._throttle_history.append(throttle)
        self._throttle_history = self._throttle_history[-self.MAX_THROTTLE_HISTORY:]

        #self._car.control(steering_angle, throttle)
        self._car.control(sum(self._steering_history[-15:])/self.MAX_STEERING_HISTORY, sum(self._throttle_history[-15:])/self.MAX_THROTTLE_HISTORY)
```
最後，講完每個物件的功能，來到我們的主程式。主程式包含與模擬器之間的網路溝通，負責建立AutoDrive、Car物件。
```python
if __name__ == "__main__":
    import shutil
    import argparse
    from datetime import datetime

    import socketio
    import eventlet
    import eventlet.wsgi
    from flask import Flask

    parser = argparse.ArgumentParser(description='AutoDriveBot')
    parser.add_argument(
        'record',
        type=str,
        nargs='?',
        default='',
        help='Path to image folder to record the images.'
    )
    args = parser.parse_args()

    if args.record:
        if not os.path.exists(args.record):
            os.makedirs(args.record)
        logit("Start recording images to %s..." % args.record)

    sio = socketio.Server()
    def send_control(steering_angle, throttle):    	  
        sio.emit(
            "steer",
            data={
                'steering_angle': str(steering_angle),
                'throttle': str(throttle)
            },
            skip_sid=True)
        #print "emit control " +str(datetime.now())
                   
    def send_restart():
        sio.emit(
            "restart",
            data={},
            skip_sid=True)

    car = Car(control_function = send_control)
    drive = AutoDrive(car, args.record)

    @sio.on('telemetry')
    def telemetry(sid, dashboard):
        if dashboard:
            car.on_dashboard(dashboard)
        else:
            sio.emit('manual', data={}, skip_sid=True)

    @sio.on('connect')
    def connect(sid, environ):
        send_restart()
        car.control(0, 0)

    app = socketio.Middleware(sio, Flask(__name__))
    eventlet.wsgi.server(eventlet.listen(('', 4567)), app)

```
