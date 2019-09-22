# 系統架構

Sample bot包含以下系統:
- Car
- PID
- Image Processor
- Auto Drive

![](images/introduction/structure.png)

### PID

負責PID的運算，更新，相關的邏輯

### ImageProcessor

負責處理所有影像相關的邏輯。 例如測試畫面顯示、色彩的正規化、影像畫面裁切、線段尋找。  
因為是透過影像計算方向盤角度，因此角度計算的功能也被包含在這個物件內(find_steering_angel_by_line, find_steering_angel_by_color)。

### Car

負責處理模擬器與控制器的介面，將模擬器的資料轉給處理腳色。

### AutoDrive

負責整合型的工作，像是串接影像與方向盤角度、何時該剎車、何時該倒車。
由AutoDrive物件負責運算模擬器所需要的資料，轉交給Car去回給模擬器。

