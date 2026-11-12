# FSR成品模块图片来源

保存日期：2026-11-07。图片按原始字节保存，未裁剪、重绘或修订商家文字；CDN路径以`.jpg`结尾，但实际响应格式为WebP，因此本地使用`.webp`扩展名。

用户本轮提供模块功能对比表与RP-C30ST-K100图片。为使Markdown能在本地显示，另从同商家的公开商品素材保存对应图片；对比表所在详情图片还包含上方使用示例。它们是商家资料，不是本项目实测结果、精度认证或实时库存证明。单路AO下限在不同图片版本有0V/0.1V差异，按实物测基线。C20图是额外补充，不能把C30尺寸用于C20。

| 本地图片 | 商家公开素材 |
|---|---|
| [模块对比](fsr_module_comparison_vendor.webp) | [原图](https://gw.alicdn.com/imgextra/i1/3382252551/O1CN01yJu2JQ1UiPOKjJp3p_!!3382252551.jpg) |
| [模块接口](fsr_module_pinout_vendor.webp) | [原图](https://gw.alicdn.com/imgextra/i4/3382252551/O1CN01QPXS8s1UiPOQAYvrv_!!3382252551.jpg) |
| [C20尺寸](rp_c20st_k100_vendor.webp) | [原图](https://gw.alicdn.com/imgextra/i3/3382252551/O1CN01qTpuw91UiPPPFeRNY_!!3382252551.jpg) |
| [C30尺寸](rp_c30st_k100_vendor.webp) | [原图](https://gw.alicdn.com/imgextra/i1/3382252551/O1CN01ytFMKg1UiPPMxGtr5_!!3382252551.jpg) |

定位页面：[含C20/C30与模块接口图的第三方镜像](https://www.ebuy7.com/id/large-size-and-large-range-flexible-film-pressure-sensor-50kg100kg-resistive-pressure-sensitive-force-sensitive.html)、[含模块对比图的第三方镜像](https://www.ebuy7.com/ja/fsr402-resistive-thin-film-pressure-sensor-flexible-force-sensitive-tactile-sensing-module-robot-rfp602.html)。仅用来定位商家原图，不采用镜像机器生成FAQ作为技术参数，不视为原淘宝链接已验证可购买。

新绘的[接线图](pcb_fsr_module_connection.svg)属于本项目接口提案，源脚本为[draw_fsr_module_connection.py](draw_fsr_module_connection.py)。它没有复制或推定商家模块的内部电路。

重建命令（仓库根目录）：

```powershell
python doc/assets/draw_fsr_module_connection.py
powershell.exe -NoProfile -ExecutionPolicy Bypass -File doc/assets/render_pcb_reference.ps1 -SvgNames pcb_fsr_module_connection.svg
```

历史`pcb_fsr_domestic_reference`、`pcb_fsr_a401_reference`图片不再作为当前FSR连接依据；它们与旧电源参考图保留供历史追溯。当前FSR按主文档第5～7节及新模块接线图执行，当前电源按第2.4节执行。
