# epd-398-fw

HanerQAQ/3.98inch_NFC_EPD 固件的重新编译版（个人非商业使用，遵守 PolyForm-Noncommercial-1.0.0）。

## 与原版的差异
- SPI 时钟 7MHz -> 400kHz（长杜邦线不稳）
- 多速率自动回退 400k/100k/50k/25k
- 启动时打印引脚电气自检（BUSY 上拉/下拉对比）
- app 分区 1MB -> 3MB

上游: https://github.com/HanerQAQ/3.98inch_NFC_EPD
