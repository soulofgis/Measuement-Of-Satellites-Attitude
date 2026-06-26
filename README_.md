# 航天器姿态测量方案
  
本文档描述当前仿真实验中的轨道参数、姿态敏感器配置、星敏感器定姿、太阳敏感器与地球敏感器组合定姿、陀螺仪模拟测量，以及基于误差状态卡尔曼滤波的姿态更新方法。
  
本文统一使用如下坐标变换记号：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{a\leftarrow%20b}\boldsymbol{v}_b=\boldsymbol{v}_a"/></p>  
  
  
即 <img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{a\leftarrow%20b}"/> 表示从 <img src="https://latex.codecogs.com/gif.latex?b"/> 系到 <img src="https://latex.codecogs.com/gif.latex?a"/> 系的方向余弦矩阵。姿态四元数 <img src="https://latex.codecogs.com/gif.latex?\mathbf{q}_{a\leftarrow%20b}"/> 与 <img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{a\leftarrow%20b}"/> 表示同一个姿态。
  
---
  
## 1. 轨道参数
  
当前卫星轨道参考 GRACE-FO，采用小椭圆近极地轨道：
  
- 轨道类型：小椭圆轨道
- 近地点高度：<img src="https://latex.codecogs.com/gif.latex?300\%20\mathrm{km}"/>
- 远地点高度：<img src="https://latex.codecogs.com/gif.latex?500\%20\mathrm{km}"/>
- 轨道倾角：约 <img src="https://latex.codecogs.com/gif.latex?89^\circ"/>
- 近地点幅角：<img src="https://latex.codecogs.com/gif.latex?267.7077^\circ"/>
- 升交点赤经：<img src="https://latex.codecogs.com/gif.latex?99.6348^\circ"/>
- 当前真近点角：<img src="https://latex.codecogs.com/gif.latex?90^\circ"/>
  
---
  
## 2. 卫星本体与姿态任务
  
由于给定转动惯量无法直接对应质量均匀长方体：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\begin{gathered}a^2=\frac{6}{m}(I_y+I_z-I_x)=\frac{1680}{m}\\b^2=\frac{6}{m}(I_x+I_z-I_y)=\frac{-480}{m}\\c^2=\frac{6}{m}(I_x+I_y-I_z)=\frac{1920}{m}\end{gathered}"/></p>  
  
  
因此仿真中将卫星尺寸设为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?1.2\%20\mathrm{m}\times%204.0\%20\mathrm{m}\times%201.5\%20\mathrm{m}"/></p>  
  
  
卫星带太阳帆板。帆板法线尽量跟踪太阳方向，但不要求整星姿态随太阳方向变化。整星姿态控制目标仍为对地指向。帆板具有独立转动机构，因此帆板姿态调整不改变卫星本体三轴姿态稳定任务。
  
---
  
## 3. 轨道坐标系定义
  
本文采用的轨道坐标系为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\hat{\boldsymbol{x}}_o:\text{横向方向，圆轨道时近似为速度方向}"/></p>  
  
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\hat{\boldsymbol{y}}_o:\text{负轨道法线方向}"/></p>  
  
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\hat{\boldsymbol{z}}_o:\text{地心方向，径向向内}"/></p>  
  
  
设卫星在惯性系下的位置和速度为 <img src="https://latex.codecogs.com/gif.latex?\boldsymbol{r}_i,\boldsymbol{v}_i"/>，轨道角动量为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{h}_i=\boldsymbol{r}_i\times%20\boldsymbol{v}_i"/></p>  
  
  
则：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\hat{\boldsymbol{z}}_o^i=-\frac{\boldsymbol{r}_i}{\|\boldsymbol{r}_i\|}"/></p>  
  
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\hat{\boldsymbol{y}}_o^i=-\frac{\boldsymbol{h}_i}{\|\boldsymbol{h}_i\|}"/></p>  
  
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\hat{\boldsymbol{x}}_o^i=\hat{\boldsymbol{y}}_o^i\times%20\hat{\boldsymbol{z}}_o^i"/></p>  
  
  
因此轨道系到惯性系的转换矩阵为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{i\leftarrow%20o}=\begin{bmatrix}\hat{\boldsymbol{x}}_o^i%20&amp;\hat{\boldsymbol{y}}_o^i%20&amp;\hat{\boldsymbol{z}}_o^i\end{bmatrix}"/></p>  
  
  
惯性系到轨道系为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{o\leftarrow%20i}=\mathbf{C}_{i\leftarrow%20o}^{T}"/></p>  
  
  
如果从经典 RSW 坐标系出发：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\hat{\boldsymbol{R}}=\frac{\boldsymbol{r}_i}{\|\boldsymbol{r}_i\|},\qquad\hat{\boldsymbol{W}}=\frac{\boldsymbol{r}_i\times\boldsymbol{v}_i}{\|\boldsymbol{r}_i\times\boldsymbol{v}_i\|},\qquad\hat{\boldsymbol{S}}=\hat{\boldsymbol{W}}\times\hat{\boldsymbol{R}}"/></p>  
  
  
则：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{i\leftarrow%20RSW}=\mathbf{R}_3(\Omega)\mathbf{R}_1(i)\mathbf{R}_3(\omega+f)"/></p>  
  
  
当前轨道系与 RSW 的关系为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\hat{\boldsymbol{x}}_o=\hat{\boldsymbol{S}},\qquad\hat{\boldsymbol{y}}_o=-\hat{\boldsymbol{W}},\qquad\hat{\boldsymbol{z}}_o=-\hat{\boldsymbol{R}}"/></p>  
  
  
所以：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{i\leftarrow%20o}=\mathbf{C}_{i\leftarrow%20RSW}\begin{bmatrix}0%20&amp;%200%20&amp;%20-1\\1%20&amp;%200%20&amp;%200\\0%20&amp;%20-1%20&amp;%200\end{bmatrix}"/></p>  
  
  
---
  
## 4. 姿态敏感器配置
  
本次仿真使用：
  
- 星敏感器：2 个
- 地球敏感器：1 个
- 数字式太阳敏感器：1 个
- 三轴陀螺仪：1 个
  
太阳敏感器与星敏感器在定姿原理上都提供惯性方向矢量在敏感器坐标系下的观测。星敏感器使用两颗恒星方向做双矢量定姿；太阳敏感器可与地球敏感器组合，使用太阳方向和地心方向做双矢量定姿。
  
---
  
## 5. 星敏感器测量建模
  
### 5.1 星敏感器安装关系
  
两个星敏感器的安装光轴在本体系下为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{a}_{1}^{b}=\begin{bmatrix}0\\0\\-0.75\end{bmatrix},\qquad\boldsymbol{a}_{2}^{b}=\begin{bmatrix}0\\0.6\\0\end{bmatrix}"/></p>  
  
  
归一化后：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\hat{\boldsymbol{a}}_{1}^{b}=\begin{bmatrix}0\\0\\-1\end{bmatrix},\qquad\hat{\boldsymbol{a}}_{2}^{b}=\begin{bmatrix}0\\1\\0\end{bmatrix}"/></p>  
  
  
对应星敏测量坐标系中的方向为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\hat{\boldsymbol{a}}_{1}^{s}=\begin{bmatrix}0\\0\\1\end{bmatrix},\qquad\hat{\boldsymbol{a}}_{2}^{s}=\begin{bmatrix}0\\1\\0\end{bmatrix}"/></p>  
  
  
若将二者视为同一等效星敏测量坐标系中的两根已知方向轴，则满足：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{b\leftarrow%20s}\hat{\boldsymbol{a}}_{1}^{s}=\hat{\boldsymbol{a}}_{1}^{b}"/></p>  
  
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{b\leftarrow%20s}\hat{\boldsymbol{a}}_{2}^{s}=\hat{\boldsymbol{a}}_{2}^{b}"/></p>  
  
  
可取：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{b\leftarrow%20s}=\begin{bmatrix}-1%20&amp;%200%20&amp;%200\\0%20&amp;%201%20&amp;%200\\0%20&amp;%200%20&amp;%20-1\end{bmatrix}"/></p>  
  
  
其逆变换为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{s\leftarrow%20b}=\mathbf{C}_{b\leftarrow%20s}^{T}"/></p>  
  
  
注意：本文按“两个星敏感器共享同一个星敏测量坐标系”处理，因此可使用同一个公共安装矩阵 <img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{b\leftarrow%20s}"/>。若后续改成两个星敏各自独立输出坐标系，则需要分别建立 <img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{b\leftarrow%20s_1}"/>、<img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{b\leftarrow%20s_2}"/>。
  
### 5.2 星敏感器前向仿真
  
星敏感器测量的是惯性恒星方向矢量在星敏测量坐标系下的表达。
  
设某颗参考星在惯性系下的单位矢量为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{v}_{i}"/></p>  
  
  
真实姿态为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{i\leftarrow%20b}=\mathbf{C}_{i\leftarrow%20o}\mathbf{C}_{o\leftarrow%20b}"/></p>  
  
  
则：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{b\leftarrow%20i}=\mathbf{C}_{i\leftarrow%20b}^{T}"/></p>  
  
  
星敏感器的理想测量为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{v}_{s}=\mathbf{C}_{s\leftarrow%20b}\mathbf{C}_{b\leftarrow%20i}\boldsymbol{v}_{i}"/></p>  
  
  
加入测量噪声后：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\tilde{\boldsymbol{v}}_{s}=\operatorname{norm}\left(\boldsymbol{v}_{s}+\boldsymbol{\eta}_{s}\right)"/></p>  
  
  
其中 <img src="https://latex.codecogs.com/gif.latex?\operatorname{norm}(\cdot)"/> 表示归一化为单位矢量。
  
星敏感器测量精度为 <img src="https://latex.codecogs.com/gif.latex?10&#39;&#39;"/>，对应：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\sigma_s=10\frac{\pi}{180\times3600}\approx4.848\times10^{-5}\%20\mathrm{rad}"/></p>  
  
  
仿真中可用小角度噪声生成方向误差。更推荐的方式是先生成一个垂直于 <img src="https://latex.codecogs.com/gif.latex?\boldsymbol{v}_s"/> 的小角度扰动，再归一化，而不是直接在三个分量上独立加噪。
  
### 5.3 星敏感器双矢量定姿
  
使用两颗参考星：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{v}_{i}^{1},\qquad\boldsymbol{v}_{i}^{2}"/></p>  
  
  
由星敏测量得到：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\tilde{\boldsymbol{v}}_{s}^{1},\qquad\tilde{\boldsymbol{v}}_{s}^{2}"/></p>  
  
  
先转到本体系：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\tilde{\boldsymbol{v}}_{b}^{j}=\mathbf{C}_{b\leftarrow%20s}\tilde{\boldsymbol{v}}_{s}^{j},\qquad%20j=1,2"/></p>  
  
  
再用 <img src="https://latex.codecogs.com/gif.latex?\tilde{\boldsymbol{v}}_{b}^{1},\tilde{\boldsymbol{v}}_{b}^{2}"/> 与 <img src="https://latex.codecogs.com/gif.latex?\boldsymbol{v}_{i}^{1},\boldsymbol{v}_{i}^{2}"/> 做双矢量定姿，得到星敏绝对姿态测量：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{i\leftarrow%20b}^{star}"/></p>  
  
  
或等价四元数：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{q}_{i\leftarrow%20b}^{star}"/></p>  
  
  
定姿前应检查两组矢量夹角一致性：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\Delta\theta=\left|\arccos\left((\boldsymbol{v}_{i}^{1})^T\boldsymbol{v}_{i}^{2}\right)-\arccos\left((\tilde{\boldsymbol{v}}_{b}^{1})^T\tilde{\boldsymbol{v}}_{b}^{2}\right)\right|"/></p>  
  
  
若 <img src="https://latex.codecogs.com/gif.latex?\Delta\theta"/> 过大，说明测量不相容，应拒绝该次星敏更新或增大星敏测量噪声矩阵 <img src="https://latex.codecogs.com/gif.latex?\mathbf{R}"/>。
  
---
  
## 6. 太阳敏感器与地球敏感器双矢量定姿
  
### 6.1 是否可以组合定姿
  
可以使用一个太阳敏感器和一个地球敏感器做双矢量定姿。其本质仍是 Wahba/TRIAD 问题：
  
- 太阳敏感器提供太阳方向在本体系下的测量。
- 地球敏感器提供地心方向在本体系下的测量。
- 太阳方向和地心方向在惯性系下都可以作为参考矢量。
  
只要太阳方向和地心方向不接近平行或反平行，两者即可确定完整三轴姿态：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{i\leftarrow%20b}^{sun-earth}"/></p>  
  
  
但如果：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\left\|\boldsymbol{s}_i\times\boldsymbol{n}_i\right\|\approx%200"/></p>  
  
  
则双矢量定姿病态，应拒绝该次太阳-地球组合定姿更新。
  
### 6.2 太阳敏感器与地球敏感器安装关系
  
太阳敏感器和地球敏感器安装在星敏感器的对立面，且仪器测量坐标系与前文星敏感器使用同一个公共测量坐标系。因此太阳敏感器、地球敏感器与星敏感器共用同一个安装矩阵：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{b\leftarrow%20s}=\begin{bmatrix}-1%20&amp;%200%20&amp;%200\\0%20&amp;%201%20&amp;%200\\0%20&amp;%200%20&amp;%20-1\end{bmatrix}"/></p>  
  
  
太阳敏感器安装轴在本体系下为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{a}_{sun}^{b}=\begin{bmatrix}0\\-0.6\\0\end{bmatrix}"/></p>  
  
  
归一化后：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\hat{\boldsymbol{a}}_{sun}^{b}=\begin{bmatrix}0\\-1\\0\end{bmatrix}"/></p>  
  
  
在公共仪器测量坐标系中，对应方向为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\hat{\boldsymbol{a}}_{sun}^{s}=\begin{bmatrix}0\\-1\\0\end{bmatrix}"/></p>  
  
  
满足：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{b\leftarrow%20s}\hat{\boldsymbol{a}}_{sun}^{s}=\hat{\boldsymbol{a}}_{sun}^{b}"/></p>  
  
  
地球敏感器安装轴在本体系下为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{a}_{earth}^{b}=\begin{bmatrix}0\\0\\0.75\end{bmatrix}"/></p>  
  
  
归一化后：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\hat{\boldsymbol{a}}_{earth}^{b}=\begin{bmatrix}0\\0\\1\end{bmatrix}"/></p>  
  
  
在公共仪器测量坐标系中，对应方向为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\hat{\boldsymbol{a}}_{earth}^{s}=\begin{bmatrix}0\\0\\-1\end{bmatrix}"/></p>  
  
  
满足：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{b\leftarrow%20s}\hat{\boldsymbol{a}}_{earth}^{s}=\hat{\boldsymbol{a}}_{earth}^{b}"/></p>  
  
  
后文为避免符号过多，太阳敏感器和地球敏感器统一使用：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{b\leftarrow%20inst}=\mathbf{C}_{b\leftarrow%20s}"/></p>  
  
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{inst\leftarrow%20b}=\mathbf{C}_{b\leftarrow%20inst}^{T}"/></p>  
  
  
### 6.3 太阳敏感器前向仿真
  
设太阳方向在惯性系下的单位矢量为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{s}_i"/></p>  
  
  
该矢量可由太阳星历计算，也可在简化仿真中直接给定。真实姿态为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{i\leftarrow%20b}"/></p>  
  
  
则太阳方向在公共仪器测量坐标系下的理想测量为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{s}_{inst}=\mathbf{C}_{inst\leftarrow%20b}\mathbf{C}_{b\leftarrow%20i}\boldsymbol{s}_i"/></p>  
  
  
加入测量噪声后：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\tilde{\boldsymbol{s}}_{inst}=\operatorname{norm}\left(\boldsymbol{s}_{inst}+\boldsymbol{\eta}_{sun}\right)"/></p>  
  
  
太阳敏感器精度可暂取：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\sigma_{sun}=0.1^\circ=1.745\times10^{-3}\%20\mathrm{rad}"/></p>  
  
  
定姿时先转到本体系：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\tilde{\boldsymbol{s}}_{b}=\mathbf{C}_{b\leftarrow%20inst}\tilde{\boldsymbol{s}}_{inst}"/></p>  
  
  
### 6.4 地球敏感器前向仿真
  
当前轨道系中，地心方向为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{n}_{o}=\begin{bmatrix}0\\0\\1\end{bmatrix}"/></p>  
  
  
惯性系下地心方向参考矢量为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{n}_{i}=\mathbf{C}_{i\leftarrow%20o}\boldsymbol{n}_{o}=-\frac{\boldsymbol{r}_i}{\|\boldsymbol{r}_i\|}"/></p>  
  
  
地心方向在公共仪器测量坐标系下的理想测量为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{n}_{inst}=\mathbf{C}_{inst\leftarrow%20b}\mathbf{C}_{b\leftarrow%20i}\boldsymbol{n}_{i}"/></p>  
  
  
加入地球敏感器噪声后：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\tilde{\boldsymbol{n}}_{inst}=\operatorname{norm}\left(\boldsymbol{n}_{inst}+\boldsymbol{\eta}_{e}\right)"/></p>  
  
  
定姿时转回本体系：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\tilde{\boldsymbol{n}}_{b}=\mathbf{C}_{b\leftarrow%20inst}\tilde{\boldsymbol{n}}_{inst}"/></p>  
  
  
地球敏感器精度可取：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\sigma_e=0.1^\circ=1.745\times10^{-3}\%20\mathrm{rad}"/></p>  
  
  
### 6.5 太阳-地球双矢量定姿
  
双矢量定姿使用两组对应矢量：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\text{惯性系参考矢量：}\qquad\boldsymbol{s}_i,\quad\boldsymbol{n}_i"/></p>  
  
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\text{本体系测量矢量：}\qquad\tilde{\boldsymbol{s}}_b,\quad\tilde{\boldsymbol{n}}_b"/></p>  
  
  
通过 TRIAD 或 Wahba/QUEST 可得到：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{i\leftarrow%20b}^{sun-earth}"/></p>  
  
  
或等价四元数：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{q}_{sun-earth}"/></p>  
  
  
定姿前应进行夹角一致性检查：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\Delta\theta_{sun-earth}=\left|\arccos(\boldsymbol{s}_i^T\boldsymbol{n}_i)-\arccos(\tilde{\boldsymbol{s}}_b^T\tilde{\boldsymbol{n}}_b)\right|"/></p>  
  
  
若：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\Delta\theta_{sun-earth}&gt;\theta_{gate}"/></p>  
  
  
则说明太阳敏感器和地球敏感器测量不相容，应拒绝该次组合定姿或增大测量噪声矩阵。
  
因为太阳敏感器和地球敏感器精度通常低于星敏感器，所以太阳-地球组合定姿的测量噪声矩阵应显著大于星敏定姿的噪声矩阵：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{R}_{sun-earth}=\sigma_{sun-earth}^{2}\mathbf{I}_3"/></p>  
  
  
其中 <img src="https://latex.codecogs.com/gif.latex?\sigma_{sun-earth}"/> 可先按 <img src="https://latex.codecogs.com/gif.latex?0.1^\circ\sim0.2^\circ"/> 量级设置，再根据仿真误差调参。
  
---
  
## 7. 陀螺仪测量建模
  
### 7.1 陀螺仪测量量
  
陀螺仪测量的是：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{\omega}_{ib}^{b}"/></p>  
  
  
即本体系 <img src="https://latex.codecogs.com/gif.latex?b"/> 相对于惯性系 <img src="https://latex.codecogs.com/gif.latex?i"/> 的角速度，并表达在本体系中。
  
测量模型为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{\omega}_{m}^{b}=\boldsymbol{\omega}_{ib}^{b}+\boldsymbol{\eta}_{g}"/></p>  
  
  
本文暂不考虑零偏，因此无 bias 项。
  
给定陀螺测量精度：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?0.001\frac{\mathrm{deg}}{\mathrm{h}}=\frac{0.001}{3600}\frac{\mathrm{deg}}{\mathrm{s}}\approx2.78\times10^{-7}\%20\mathrm{deg/s}=4.85\times10^{-9}\%20\mathrm{rad/s}"/></p>  
  
  
因此：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{\eta}_{g}\sim\mathcal{N}\left(\boldsymbol{0},\sigma_g^2\mathbf{I}_3\right),\qquad\sigma_g=4.85\times10^{-9}\%20\mathrm{rad/s}"/></p>  
  
  
注意：这里按题设将 <img src="https://latex.codecogs.com/gif.latex?0.001^\circ/\mathrm{h}"/> 直接作为每次角速度测量的标准差使用。若后续要按 Allan 方差或角随机游走建模，<img src="https://latex.codecogs.com/gif.latex?\mathbf{Q}"/> 的离散化方式需要重新定义。
  
### 7.2 由轨道运动得到陀螺理想输出
  
轨道系相对于惯性系的角速度大小为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\omega_o=\frac{\|\boldsymbol{h}_i\|}{\|\boldsymbol{r}_i\|^2}"/></p>  
  
  
方向沿正轨道法线，即沿 <img src="https://latex.codecogs.com/gif.latex?\boldsymbol{h}_i"/>。由于当前轨道系的 <img src="https://latex.codecogs.com/gif.latex?\hat{\boldsymbol{y}}_o"/> 为负轨道法线方向，所以：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{\omega}_{io}^{o}=\begin{bmatrix}0\\-\omega_o\\0\end{bmatrix}"/></p>  
  
  
如果本体系相对于轨道系固定：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{o\leftarrow%20b}=\text{常值}"/></p>  
  
  
则：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{\omega}_{ib}^{b}=\mathbf{C}_{b\leftarrow%20o}\boldsymbol{\omega}_{io}^{o}"/></p>  
  
  
其中：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{b\leftarrow%20o}=\mathbf{C}_{o\leftarrow%20b}^{T}"/></p>  
  
  
只有当本体系与轨道系完全重合时，才有：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{\omega}_{ib}^{b}=\begin{bmatrix}0\\-\omega_o\\0\end{bmatrix}"/></p>  
  
  
如果本体系相对于轨道系还存在主动机动角速度 <img src="https://latex.codecogs.com/gif.latex?\boldsymbol{\omega}_{ob}^{b}"/>，则应使用角速度合成：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{\omega}_{ib}^{b}=\boldsymbol{\omega}_{ob}^{b}+\mathbf{C}_{b\leftarrow%20o}\boldsymbol{\omega}_{io}^{o}"/></p>  
  
  
陀螺模拟输出为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{\omega}_{gyro}^{b}=\boldsymbol{\omega}_{ib}^{b}+\boldsymbol{\eta}_{g}"/></p>  
  
  
---
  
## 8. 地球敏感器测量建模
  
地球敏感器提供当地垂线在本体系下的方向信息，可用于观测本体相对于轨道系的滚动角和俯仰角。
  
理想情况下：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\theta=\frac{1}{2}(\Delta_1+\Delta_3)=\frac{1}{2}(\Delta_2+\Delta_3)"/></p>  
  
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\varphi=\frac{1}{2}(\Delta_2-\Delta_1)=\frac{1}{2}(\Delta_3-\Delta_4)"/></p>  
  
  
仿真时可对真实滚动角、俯仰角加入零均值高斯噪声，作为地球敏感器测量输出。更推荐的滤波用法是把地球敏感器看作“地心方向矢量测量”，而不是把滚动角、俯仰角直接并入完整三轴姿态。
  
当前轨道系中，地心方向就是：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{e}_{z,o}=\begin{bmatrix}0\\0\\1\end{bmatrix}"/></p>  
  
  
由轨道系到惯性系矩阵可得地心方向在惯性系下的表达：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{n}_{i}=\mathbf{C}_{i\leftarrow%20o}\boldsymbol{e}_{z,o}"/></p>  
  
  
由当前预测姿态 <img src="https://latex.codecogs.com/gif.latex?\hat{\mathbf{C}}_{i\leftarrow%20b}^{-}"/> 得到地心方向在本体系下的预测值：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\hat{\boldsymbol{n}}_{b}=\hat{\mathbf{C}}_{b\leftarrow%20i}^{-}\boldsymbol{n}_{i}=\left(\hat{\mathbf{C}}_{i\leftarrow%20b}^{-}\right)^T\boldsymbol{n}_{i}"/></p>  
  
  
地球敏感器给出带噪声的本体系地心方向测量：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\tilde{\boldsymbol{n}}_{b}=\operatorname{norm}\left(\boldsymbol{n}_{b}+\boldsymbol{\eta}_{e}\right)"/></p>  
  
  
因此可以构造矢量残差：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{r}_{e}=\tilde{\boldsymbol{n}}_{b}-\hat{\boldsymbol{n}}_{b}"/></p>  
  
  
在右乘误差定义
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{q}_{true}=\hat{\mathbf{q}}\otimes\delta\mathbf{q}"/></p>  
  
  
下，一阶线性化为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{r}_{e}\approx\left[\hat{\boldsymbol{n}}_{b}\right]_{\times}\delta\boldsymbol{\theta}+\boldsymbol{v}_{e}"/></p>  
  
  
所以地球敏感器的量测矩阵可以写为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{H}_{e}=\left[\hat{\boldsymbol{n}}_{b}\right]_{\times}"/></p>  
  
  
由于单个方向矢量只能约束垂直于自身的两个姿态误差分量，<img src="https://latex.codecogs.com/gif.latex?\mathbf{H}_{e}"/> 的秩为 2。它可以校正横滚和俯仰，但不能校正绕地心方向的偏航误差。
  
---
  
## 9. 姿态滤波方案
  
### 9.1 总体思路
  
推荐使用误差状态卡尔曼滤波：
  
- 陀螺仪：<img src="https://latex.codecogs.com/gif.latex?50\%20\mathrm{Hz}"/>，用于高频姿态递推
- 星敏感器：<img src="https://latex.codecogs.com/gif.latex?10\%20\mathrm{Hz}"/>，用于绝对姿态校正
- 太阳敏感器：<img src="https://latex.codecogs.com/gif.latex?10\%20\mathrm{Hz}"/>，可与地球敏感器组成低精度绝对姿态量测
- 地球敏感器：<img src="https://latex.codecogs.com/gif.latex?10\%20\mathrm{Hz}"/>，可单独用于轨道系滚动/俯仰约束，也可与太阳敏感器组成双矢量定姿
  
滤波内部不直接估计欧拉角，而是维护名义四元数：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\hat{\mathbf{q}}_{i\leftarrow%20b}"/></p>  
  
  
卡尔曼滤波状态取三维小姿态误差：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\delta\boldsymbol{\theta}=\begin{bmatrix}\delta\theta_x\\\delta\theta_y\\\delta\theta_z\end{bmatrix}"/></p>  
  
  
每次测量更新后，将估计出的 <img src="https://latex.codecogs.com/gif.latex?\delta\boldsymbol{\theta}"/> 注入名义四元数，然后将误差状态重置为零。
  
### 9.2 姿态预测
  
陀螺采样周期：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\Delta%20t=\frac{1}{50}=0.02\%20\mathrm{s}"/></p>  
  
  
由陀螺测量得到角增量：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\Delta\boldsymbol{\theta}=\boldsymbol{\omega}_{m}^{b}\Delta%20t"/></p>  
  
  
构造增量四元数。小角度情况下：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\Delta\mathbf{q}\approx\begin{bmatrix}1\\\frac{1}{2}\Delta\boldsymbol{\theta}\end{bmatrix}"/></p>  
  
  
更通用的写法为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\Delta\mathbf{q}=\begin{bmatrix}\cos\frac{\Delta\theta}{2}\\\boldsymbol{u}\sin\frac{\Delta\theta}{2}\end{bmatrix}"/></p>  
  
  
其中：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\Delta\theta=\|\Delta\boldsymbol{\theta}\|,\qquad\boldsymbol{u}=\frac{\Delta\boldsymbol{\theta}}{\Delta\theta}"/></p>  
  
  
若四元数采用右乘增量，姿态预测为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\hat{\mathbf{q}}_{k+1}^{-}=\hat{\mathbf{q}}_{k}^{+}\otimes\Delta\mathbf{q}"/></p>  
  
  
然后归一化：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\hat{\mathbf{q}}_{k+1}^{-}=\frac{\hat{\mathbf{q}}_{k+1}^{-}}{\|\hat{\mathbf{q}}_{k+1}^{-}\|}"/></p>  
  
  
### 9.3 协方差预测
  
不考虑陀螺零偏时，误差状态维数为 3。右乘误差定义下：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{q}_{true}=\hat{\mathbf{q}}\otimes\delta\mathbf{q}"/></p>  
  
  
一阶离散状态转移矩阵可取：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{F}_k\approx\mathbf{I}_3-\left[\boldsymbol{\omega}_{m}^{b}\right]_{\times}\Delta%20t"/></p>  
  
  
其中：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\left[\boldsymbol{\omega}\right]_{\times}=\begin{bmatrix}0%20&amp;%20-\omega_z%20&amp;%20\omega_y\\\omega_z%20&amp;%200%20&amp;%20-\omega_x\\-\omega_y%20&amp;%20\omega_x%20&amp;%200\end{bmatrix}"/></p>  
  
  
若角速度较小、采样周期较短，也可以近似取：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{F}_k\approx%20\mathbf{I}_3"/></p>  
  
  
但更推荐保留上面的叉乘项。
  
按当前题设，单步角增量噪声标准差为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\sigma_{\Delta\theta}=\sigma_g\Delta%20t=4.85\times10^{-9}\times0.02=9.70\times10^{-11}\%20\mathrm{rad}"/></p>  
  
  
因此离散过程噪声可取：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{Q}_k=\sigma_{\Delta\theta}^{2}\mathbf{I}_3"/></p>  
  
  
协方差预测：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{P}_{k+1}^{-}=\mathbf{F}_k\mathbf{P}_{k}^{+}\mathbf{F}_k^{T}+\mathbf{Q}_k"/></p>  
  
  
### 9.4 星敏感器更新
  
星敏感器通过双矢量定姿得到绝对姿态测量：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{q}_{star,k}\approx\mathbf{q}_{i\leftarrow%20b,k}"/></p>  
  
  
使用右乘误差定义时，星敏残差四元数取：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\delta\mathbf{q}_{z}=\left(\hat{\mathbf{q}}_{k}^{-}\right)^{-1}\otimes\mathbf{q}_{star,k}"/></p>  
  
  
若：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\delta\mathbf{q}_{z}=\begin{bmatrix}\delta%20q_0\\\delta\boldsymbol{q}_v\end{bmatrix}"/></p>  
  
  
为避免四元数正负号跳变，先保证：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\delta%20q_0\ge%200"/></p>  
  
  
若 <img src="https://latex.codecogs.com/gif.latex?\delta%20q_0&lt;0"/>，则令：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\delta\mathbf{q}_{z}\leftarrow-\delta\mathbf{q}_{z}"/></p>  
  
  
小角度测量残差为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{z}_k\approx2\delta\boldsymbol{q}_v"/></p>  
  
  
测量方程为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{z}_k=\mathbf{H}\delta\boldsymbol{\theta}_k+\boldsymbol{v}_k"/></p>  
  
  
其中：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{H}=\mathbf{I}_3"/></p>  
  
  
星敏姿态测量噪声矩阵可取：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{R}_{star}=\sigma_s^2\mathbf{I}_3"/></p>  
  
  
若星敏定姿来自双矢量 TRIAD，且两个矢量夹角一致性较差，应增大 <img src="https://latex.codecogs.com/gif.latex?\mathbf{R}_{star}"/> 或直接拒绝该次更新。
  
卡尔曼增益：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{K}_k=\mathbf{P}_{k}^{-}\mathbf{H}^{T}\left(\mathbf{H}\mathbf{P}_{k}^{-}\mathbf{H}^{T}+\mathbf{R}_{star}\right)^{-1}"/></p>  
  
  
误差状态估计：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\delta\hat{\boldsymbol{\theta}}_k=\mathbf{K}_k\boldsymbol{z}_k"/></p>  
  
  
协方差更新建议使用 Joseph 形式：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{P}_k^{+}=\left(\mathbf{I}-\mathbf{K}_k\mathbf{H}\right)\mathbf{P}_k^{-}\left(\mathbf{I}-\mathbf{K}_k\mathbf{H}\right)^T+\mathbf{K}_k\mathbf{R}_{star}\mathbf{K}_k^T"/></p>  
  
  
将误差状态注入四元数：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\delta\hat{\mathbf{q}}_k\approx\begin{bmatrix}1\\\frac{1}{2}\delta\hat{\boldsymbol{\theta}}_k\end{bmatrix}"/></p>  
  
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\hat{\mathbf{q}}_k^{+}=\hat{\mathbf{q}}_k^{-}\otimes\delta\hat{\mathbf{q}}_k"/></p>  
  
  
归一化：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\hat{\mathbf{q}}_k^{+}=\frac{\hat{\mathbf{q}}_k^{+}}{\|\hat{\mathbf{q}}_k^{+}\|}"/></p>  
  
  
误差注入后，误差状态重置为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\delta\boldsymbol{\theta}\leftarrow%20\boldsymbol{0}"/></p>  
  
  
### 9.5 太阳-地球组合定姿更新
  
太阳敏感器与地球敏感器双矢量定姿得到：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{q}_{sun-earth,k}\approx\mathbf{q}_{i\leftarrow%20b,k}"/></p>  
  
  
其卡尔曼更新形式与星敏感器更新完全一致，只是测量噪声矩阵更大。
  
使用右乘误差定义时，残差四元数为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\delta\mathbf{q}_{z,se}=\left(\hat{\mathbf{q}}_{k}^{-}\right)^{-1}\otimes\mathbf{q}_{sun-earth,k}"/></p>  
  
  
若：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\delta\mathbf{q}_{z,se}=\begin{bmatrix}\delta%20q_0\\\delta\boldsymbol{q}_v\end{bmatrix}"/></p>  
  
  
先处理四元数符号：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\delta%20q_0\ge%200"/></p>  
  
  
若 <img src="https://latex.codecogs.com/gif.latex?\delta%20q_0&lt;0"/>，则令：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\delta\mathbf{q}_{z,se}\leftarrow-\delta\mathbf{q}_{z,se}"/></p>  
  
  
小角度残差为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{z}_{se}\approx2\delta\boldsymbol{q}_v"/></p>  
  
  
量测矩阵为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{H}_{se}=\mathbf{I}_3"/></p>  
  
  
测量噪声矩阵为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{R}_{se}=\sigma_{sun-earth}^{2}\mathbf{I}_3"/></p>  
  
  
然后按标准卡尔曼更新：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{K}_{se}=\mathbf{P}^{-}\mathbf{H}_{se}^{T}\left(\mathbf{H}_{se}\mathbf{P}^{-}\mathbf{H}_{se}^{T}+\mathbf{R}_{se}\right)^{-1}"/></p>  
  
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\delta\hat{\boldsymbol{\theta}}_{se}=\mathbf{K}_{se}\boldsymbol{z}_{se}"/></p>  
  
  
再将 <img src="https://latex.codecogs.com/gif.latex?\delta\hat{\boldsymbol{\theta}}_{se}"/> 注入名义四元数，并重置误差状态。
  
工程使用建议：
  
- 星敏感器可用时，优先使用星敏感器作为高精度绝对姿态更新。
- 星敏感器不可用或需要冗余校验时，使用太阳-地球双矢量定姿。
- 若太阳方向与地心方向夹角过小，拒绝太阳-地球组合更新。
- 太阳-地球组合定姿的 <img src="https://latex.codecogs.com/gif.latex?\mathbf{R}_{se}"/> 应明显大于星敏感器的 <img src="https://latex.codecogs.com/gif.latex?\mathbf{R}_{star}"/>。
  
### 9.6 地球敏感器单独矢量更新
  
如果不做太阳-地球双矢量定姿，也可以把地球敏感器作为单独方向矢量量测并入误差状态滤波。
  
由当前预测姿态计算地心方向在本体系中的预测值：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\hat{\boldsymbol{n}}_b=\left(\hat{\mathbf{C}}_{i\leftarrow%20b}^{-}\right)^T\boldsymbol{n}_i"/></p>  
  
  
地球敏感器测得：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\tilde{\boldsymbol{n}}_b"/></p>  
  
  
构造三维矢量残差：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{z}_e=\tilde{\boldsymbol{n}}_b-\hat{\boldsymbol{n}}_b"/></p>  
  
  
一阶线性化：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\boldsymbol{z}_e\approx\mathbf{H}_e\delta\boldsymbol{\theta}+\boldsymbol{v}_e"/></p>  
  
  
其中：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{H}_e=\left[\hat{\boldsymbol{n}}_b\right]_{\times}"/></p>  
  
  
对应卡尔曼更新为：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{K}_e=\mathbf{P}^{-}\mathbf{H}_e^T\left(\mathbf{H}_e\mathbf{P}^{-}\mathbf{H}_e^T+\mathbf{R}_e\right)^{-1}"/></p>  
  
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\delta\hat{\boldsymbol{\theta}}_e=\mathbf{K}_e\boldsymbol{z}_e"/></p>  
  
  
然后将 <img src="https://latex.codecogs.com/gif.latex?\delta\hat{\boldsymbol{\theta}}_e"/> 注入四元数。
  
由于单个地心方向矢量只有两个独立约束，<img src="https://latex.codecogs.com/gif.latex?\mathbf{H}_e"/> 秩为 2，只能校正横滚和俯仰，不能校正绕地心方向的偏航误差。
  
---
  
## 10. 推荐仿真流程
  
1. 由轨道六根数或轨道状态 <img src="https://latex.codecogs.com/gif.latex?\boldsymbol{r}_i,\boldsymbol{v}_i"/> 计算 <img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{i\leftarrow%20o}"/>。
2. 给定真实本体系相对于轨道系姿态 <img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{o\leftarrow%20b}"/>，得到真实惯性姿态：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{i\leftarrow%20b}=\mathbf{C}_{i\leftarrow%20o}\mathbf{C}_{o\leftarrow%20b}"/></p>  
  
  
3. 用两颗参考星惯性方向 <img src="https://latex.codecogs.com/gif.latex?\boldsymbol{v}_i^1,\boldsymbol{v}_i^2"/> 前向生成星敏测量 <img src="https://latex.codecogs.com/gif.latex?\tilde{\boldsymbol{v}}_s^1,\tilde{\boldsymbol{v}}_s^2"/>。
4. 将星敏测量转到本体系，使用双矢量定姿得到 <img src="https://latex.codecogs.com/gif.latex?\mathbf{q}_{star}"/>，作为初始姿态或高精度低频绝对更新。
5. 用太阳惯性方向 <img src="https://latex.codecogs.com/gif.latex?\boldsymbol{s}_i"/> 和地心惯性方向 <img src="https://latex.codecogs.com/gif.latex?\boldsymbol{n}_i"/> 前向生成太阳敏感器、地球敏感器测量。
6. 使用 <img src="https://latex.codecogs.com/gif.latex?\boldsymbol{s}_i,\boldsymbol{n}_i"/> 与 <img src="https://latex.codecogs.com/gif.latex?\tilde{\boldsymbol{s}}_b,\tilde{\boldsymbol{n}}_b"/> 做太阳-地球双矢量定姿，得到 <img src="https://latex.codecogs.com/gif.latex?\mathbf{q}_{sun-earth}"/>，作为低精度绝对姿态更新或星敏失效时的备份更新。
7. 由轨道角速度和本体相对轨道姿态生成真实 <img src="https://latex.codecogs.com/gif.latex?\boldsymbol{\omega}_{ib}^{b}"/>。
8. 加入陀螺噪声，得到 <img src="https://latex.codecogs.com/gif.latex?\boldsymbol{\omega}_{gyro}^{b}"/>。
9. 高频使用陀螺递推 <img src="https://latex.codecogs.com/gif.latex?\hat{\mathbf{q}}_{i\leftarrow%20b}"/> 和 <img src="https://latex.codecogs.com/gif.latex?\mathbf{P}"/>。
10. 星敏感器或太阳-地球组合定姿有新数据时，用误差四元数残差进行卡尔曼更新。
11. 需要输出对地姿态时，计算：
  
<p align="center"><img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{o\leftarrow%20b}=\mathbf{C}_{o\leftarrow%20i}\mathbf{C}_{i\leftarrow%20b}"/></p>  
  
  
再转换为滚动角、俯仰角、偏航角。
  
---
  
## 11. 本次修订中明确的问题
  
- 卡尔曼滤波不应直接估计欧拉角后再转四元数，推荐使用四元数名义姿态和三维误差状态。
- 星敏测量残差不应先转欧拉角，应使用误差四元数的小角度向量 <img src="https://latex.codecogs.com/gif.latex?2\delta\boldsymbol{q}_v"/>。
- 协方差预测中的 <img src="https://latex.codecogs.com/gif.latex?\mathbf{F}"/> 可取 <img src="https://latex.codecogs.com/gif.latex?\mathbf{I}-[\boldsymbol{\omega}_m^b]_\times\Delta%20t"/>，短周期低角速时才近似为 <img src="https://latex.codecogs.com/gif.latex?\mathbf{I}"/>。
- 陀螺理想输出只有在本体系与轨道系完全重合时才等于 <img src="https://latex.codecogs.com/gif.latex?[0,-\omega_o,0]^T"/>，一般情况下应乘 <img src="https://latex.codecogs.com/gif.latex?\mathbf{C}_{b\leftarrow%20o}"/>。
- RSW 法向量应为 <img src="https://latex.codecogs.com/gif.latex?(\boldsymbol{r}\times\boldsymbol{v})/\|\boldsymbol{r}\times\boldsymbol{v}\|"/>，不是 <img src="https://latex.codecogs.com/gif.latex?\boldsymbol{r}/\|\boldsymbol{r}\times\boldsymbol{v}\|"/>。
- 地球敏感器只能直接约束滚动角和俯仰角，不能作为完整三轴姿态测量直接令 <img src="https://latex.codecogs.com/gif.latex?\mathbf{H}=\mathbf{I}_3"/>。
- 新增一个太阳敏感器，并将太阳方向与地心方向组合为太阳-地球双矢量定姿量测。
- 太阳-地球双矢量定姿可以提供完整三轴姿态，但当太阳方向与地心方向接近平行或反平行时必须拒绝更新。
- 太阳-地球组合定姿精度低于星敏定姿，滤波中应使用更大的 <img src="https://latex.codecogs.com/gif.latex?\mathbf{R}_{se}"/>。
  