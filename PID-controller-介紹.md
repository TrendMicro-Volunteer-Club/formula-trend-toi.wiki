# PID控制器

PID 是工程上常見的控制方法，會把輸出的數值與期望值做比較參考，來做數值調整依據。  
可以用來控制任何可被測量及可被控制變量。比如，它可以用來控制溫度、壓力、流量、化學成分、速度等等。
應用上以自駕車為例:  
- 如何確認方向盤不會打太多?
- 如何確認油門踩的好不好?
- 如何確認剎車踩的好不好?
  
這些都是透過觀察當前的現象，持續做調整的行為，  
過去駕駛會藉由觀察環境來負責調整踩油門剎車的力道，  
在自架系統中，由PID控制器來負責駕駛的腳色；藉由輸入當前的油門數值，判斷接下來要給予多少油門。  

## PID控制器 如何達到駕駛的效果?  
他的計算方式同時參考了三樣東西: 比例、積分、微分；  
分別對應到 當前誤差、過去累積的誤差、未來誤差。  
因此能夠準確與穩定性。  

> 積分 : 曲線下面積總和  
> 可想像如果X軸(y=0)是我們的目標走法，曲線是實際路徑，則這塊面積就是累積誤差。  
> ![](https://upload.wikimedia.org/wikipedia/commons/thumb/9/9f/Integral_example.svg/440px-Integral_example.svg.png)

> 微分 : 對於函數局部的線性描述  
> 假如x是時間，y = 0的線段代表目標走法，曲線是實際走法  
> 微分是當前對於曲線的切線，藉由微分可以得到"以現在為基準所產生的"未來的路線
> 就可以獲得"未來誤差"
> ![](https://upload.wikimedia.org/wikipedia/commons/f/f7/Dydx_zh.jpg)
Reference [Wiki](https://zh.wikipedia.org/wiki/PID%E6%8E%A7%E5%88%B6%E5%99%A8#%E6%AF%94%E4%BE%8B%E6%8E%A7%E5%88%B6%E9%A0%85)

所以，PID的標準公式為  
![](https://wikimedia.org/api/rest_v1/media/math/render/svg/6d0715de877e00cd15a9231f9182c17d9869ed1c)

## 參數對於車子的影響
[![self-driving car](https://img.youtube.com/vi/4Y7zG48uHRo/0.jpg)](https://www.youtube.com/watch?v=4Y7zG48uHRo)


# MPC

https://meetpatrickchiu.wordpress.com/category/%E8%B7%9F%E8%91%97%E6%B4%BE%E5%A4%A7%E6%98%9F%E5%AD%B8%E8%87%AA%E9%A7%95%E8%BB%8A/