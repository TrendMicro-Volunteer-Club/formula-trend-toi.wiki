# PID控制器

PID 是工程上常見的回饋控制計算，會把輸出的數值與期望值做比較參考，來做數值調整依據。  
將不穩定的訊號源(比如溫度、壓力、流量、速度等等)，逐漸變成穩定訊號的運算方法。

> ![](images/introduction/Pid-structure.png)

以自駕車為例，確認方向盤不會打太多? 確認油門踩的好不好? 這些都是透過觀察當前的現象，持續做調整的行為，就很適合用PID。  
過去駕駛會藉由觀察環境來負責調整踩油門剎車的力道，在自架系統中，由PID控制器來負責駕駛的腳色；藉由輸入當前的油門數值，判斷接下來要給予多少油門。  

## PID控制器 如何達到駕駛的效果?  

他的計算方式同時參考了三樣東西:當前誤差(比例)、過去累積的誤差(積分)、未來誤差(微分)。
  
PID的公式為  
$ 輸出 = K_p*當前誤差 + K_i*過去累積誤差 + K_d*未來誤差$

**積分 : 曲線下面積總和**  
可想像如果X軸(y=0)是我們的目標走法，曲線是實際路徑，則這塊面積就是累積誤差。    
![](https://upload.wikimedia.org/wikipedia/commons/thumb/9/9f/Integral_example.svg/440px-Integral_example.svg.png)

**微分 : 對於函數局部的線性描述**  
假如x是時間，y = 0的線段代表目標走法，曲線是實際走法，微分是當前對於曲線的切線，藉由微分可以得到"以現在為基準所產生的"未來的路線，就可以獲得"未來誤差"。  
![](https://upload.wikimedia.org/wikipedia/commons/f/f7/Dydx_zh.jpg)

Reference [Wiki](https://zh.wikipedia.org/wiki/PID%E6%8E%A7%E5%88%B6%E5%99%A8#%E6%AF%94%E4%BE%8B%E6%8E%A7%E5%88%B6%E9%A0%85)

## 參數對於車子的影響

### Kp
我們用方向盤控制為例，則當前誤差(Cross Track Error)
![](images/introduction/CrossTrackError.png)
  
Kp 會影響車子拉回目標路線的幅度，Kp越大轉回來的幅度變化越大，導致不穩。
![](images/introduction/P_Gain_Compare.png)

### Kd
Kd 會影響車子拉回目標路線的時間，Kd越大轉回來的時間越短。
![](images/introduction/D_Gain_Compare.png)

### Ki
用來控制是否維持走同個方向，假如  
當Ki小，對變動的反應速度較慢  
當Ki大，對變動的反應速度快，導致不穩定  
![](images/introduction/I_Gain_Compare.png)

以過彎為例，當Ki大，容易維持原本的行走方向，因此即便超過黃色的目標路線，也不會立即企圖左轉；當Ki小，則過去的方向影響低，在超過目標路線時會認為需要左轉而急轉，便會導致車輛不容易過彎。
![](images/introduction/i_Compare.png)

更詳細的內容請看影片  
[![self-driving car](https://img.youtube.com/vi/4Y7zG48uHRo/0.jpg)](https://www.youtube.com/watch?v=4Y7zG48uHRo)

這組學生的[專題報告](http://www.auto.fcu.edu.tw/wSite/public/Attachment/f1256196807019.pdf)也可以。  

關鍵字：Overshoot、自動控制、PID

---
# MPC

MPC是以動力學模擬推倒最佳路徑的作法，效果相對PID要好，但也因為模擬路線運算量增加不少。
細節可參考[這篇文章](https://meetpatrickchiu.wordpress.com/category/%E8%B7%9F%E8%91%97%E6%B4%BE%E5%A4%A7%E6%98%9F%E5%AD%B8%E8%87%AA%E9%A7%95%E8%BB%8A/)