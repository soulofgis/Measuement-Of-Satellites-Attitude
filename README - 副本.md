# README

## 卫星轨道参数——仿Grace-fo

- **轨道类型**：小椭圆轨道

- **近地点轨道高度：300km**

- **远地点轨道高度：500km**

- **轨道倾角**：约 **89°**（近极地轨道）

- **近地点辐角：267.7077°**

- **轨道升交点赤经：99.6348°**

- **当前的真近地点角：90°**

- 

## 卫星尺寸参数

- 由于转动动量的特殊数字，无法认作是质量均匀的立方体，如下：
  
  $\begin{gathered}a^2=\frac{6}{m}(I_y+I_z-I_x)=\frac{1680}{m}\\b^2=\frac{6}{m}(I_x+I_z-I_y)=\frac{-480}{m}\\c^{2}=\frac{6}{m}(I_{x}+I_{y}-I_{z})=\frac{1920}{m}\end{gathered}$

- 因此为了实际仿真的需要，将卫星尺寸设置为：长×宽×高=$1.2\ \mathrm{m}\times 4.0\ \mathrm{m}\times 1.5\ \mathrm{m}$

- 并且带上太阳能帆板，太阳帆板法线尽量跟踪太阳方向，但不要求整星姿态随太阳方向变化；**整星姿态控制目标仍为对地指向**。由于帆板具有独立转动机构，帆板姿态调整不改变卫星本体三轴姿态稳定任务。

### 卫星姿态测量敏感器

- 数字式太阳敏感器（不安装，原因如下）

- 星敏感器（2个，光轴垂直）

- 地球敏感器（1个）

- 陀螺敏感器（1个，三轴）

#### 数字式太阳敏感器介绍

- **原理**：太阳敏感器通过敏感太阳矢量的方位来确定太阳矢量在星体坐标中的方位，从而获取航天器相对于太阳方位信息的光学姿态敏感器。

- **不安装**：由于太阳敏感器与星敏感器相类似，从计算原理上来讲，都是属于获得恒星的惯性矢量方向，结合多个敏感器的测量矢量，再双矢量定姿确定本体系相对于惯性系的指向。唯一不同的是，在仿真时设定的太阳惯性矢量只有一个。而星敏感器可以使用多个来进行计算。因此为了避免重复运动，本次仿真实验值考虑星敏感器。

- **测量精度**：0.1°

- **测量频率**：10Hz

- **量测方程**：$S_s=C_fC_{bo}C_{ol}S_I$

#### 星敏感器介绍

- **原理**：敏感器的光轴在天球坐标系的坐标，即航天器的姿态在惯性坐标系下的坐标（非轨道坐标系）。

- **视场**：同上，暂不考虑。

- **测量精度**：10″（中等精度的星敏感器精度）

- **测量频率**：10Hz

- **安装矢量（本体）**：$[0,0,-0.75]m;[0,0.6,0]m$，对应星敏器测量坐标系方向向量为：$[0,0,1],[0,1,0]$

- **量测方程**：$V_{sm}=C_{f}C_{bo}C_{oI}V_{sI}\\V_{sm}/V_{sI}=C_{bo}C_{oI}$

#### 地球敏感器介绍

- **原理**：地球敏感器获取的航天器“对地”姿态信息即为当地垂线在航天器本体坐标系中的方位。

- **测量精度**：0.1°

- **测量频率**：10Hz

- **量测方程**：$\theta=\frac{1}{2}(\Delta_1+\Delta_3)=\frac{1}{2}(\Delta_2+\Delta_3)\\\varphi=\frac{1}{2}(\Delta_2-\Delta_1)=\frac{1}{2}(\Delta_3-\Delta_4)$

#### 陀螺敏感器

- **原理**：陀螺的定轴性和进动性，当前低轨卫星搭载的陀螺仪基本能够实现三轴角速度测量。

- **测量精度**：为了减少考虑按照Allan方差测量出的陀螺相关误差系数所做出的复杂补偿。这里暂时以陀螺仪最直观的测量精度表示：0.001°/h，如果陀螺的测量频率为50Hz，每次的角速度测量误差计算公式：
  
  $\begin{array}{ll}0.001\frac{\mathrm{deg}}{\mathrm{h}}=\frac{0.001}{3600}\frac{\mathrm{deg}}{\mathrm{s}}\approx2.78\times10^{-7}\mathrm{deg/s}=4.85\times10^{-9}\mathrm{rad/s}\end{array}$

- **测量方程**：
  
  $\begin{pmatrix}\omega_x^*\\\omega_y^*\\\omega_z^*\end{pmatrix}=\begin{pmatrix}\dot{\varphi}\\\dot{\theta}\\\dot{\psi}\end{pmatrix}-\begin{pmatrix}\psi\\1\\-\varphi\end{pmatrix}\omega_0$

- **测量频率**：50Hz

## 初始姿态确定过程

#### 最终目的：

航天器接收各种姿态敏感器的测量信息，通过合理的算法确定出航天器本体坐标系相对于参考坐标系（通常为轨道坐标系）的姿态偏差或者空间指向（相对于惯性系）。

<img src="file:///C:/Users/peng/AppData/Roaming/marktext/images/2026-06-15-16-04-08-image.png" title="" alt="" data-align="center">

### 测量策略

下述的测量策略，在叙述时使用的是欧拉角表达，但是实际操作过程中需全部使用姿态四元素。

#### 真实的三轴欧拉角为（2,1,3）°

#### 使用星敏感器测量值作为初始姿态值测定

##### 星敏感器测量角仿真值$V_{S}$输出与姿态转换矩阵确定

- 已知星敏感器的**安装矢量（本体）**：$[0,0,-0.75]m;[0,0.6,0]m$，对应星敏器测量坐标系方向向量为：$[0,0,1],[0,1,0]$，通过双矢量定姿可以计算得到星敏感器测量坐标系到本体坐标系的转换矩阵：

$C_{BS}=\begin{bmatrix}-1&0&0\\0&1&0\\0&0&-1\end{bmatrix}$

- 已知真实的三轴欧拉角（本体坐标系相对于轨道坐标系）为$（2,1,3）°$，由此我们可以获得本体坐标系相对于轨道坐标系的转换矩阵$C_{OB}$.
  
  - 为了简便并不是一般性考虑，本次的实验的本体坐标系与轨道坐标系在欧拉角严格为0时，三轴重合。仅在也就是说本体坐标系的$x_{b}，y_{b}，z_{b}$轴与卫星轨道坐标系$x_{o}，y_{o}，z_{o}$轴保持一致。

- 已知当前的，或者说起始阶段的轨道六根数，我们就可以获得轨道坐标系相对于惯性系的转换矩阵$C_{IO}$
  
  - 已知轨道坐标系为：
    
    $\hat{x}_o:$速度方向/横向方向
    $\hat{y}_o:$负轨道法线方向
    $\hat{z}_o:$地心方向，径向向内
  
  - 若用经典 RSW 定义：
    
    $\hat{\boldsymbol{R}}=\frac{r}{\|\boldsymbol{r}\|},\quad\hat{\boldsymbol{W}}=\frac{r}{\|\boldsymbol{r}\times\boldsymbol{v}\|},\quad\hat{\boldsymbol{S}}=\hat{\boldsymbol{W}}\times\hat{\boldsymbol{R}}$
  
  - 若由轨道根数直接表示，先有RSW坐标系转换为惯性系：
    
    $\mathbf{C}_{i\leftarrow RSW}=\mathbf{R}_3(\Omega)\mathbf{R}_1(i)\mathbf{R}_3(\omega+f)$
  
  - 由于RSW坐标系相对于当前的坐标系存在一定的变换，则当前轨道坐标系到惯性系的转换矩阵为：
    
    $\mathbf{C}_{i\leftarrow o}=\mathbf{R}_3(\Omega)\mathbf{R}_1(i)\mathbf{R}_3(\omega+f)\begin{bmatrix}0&0&-1\\1&0&0\\0&-1&0\end{bmatrix}$

- 通过上述值，我们可以获得星敏感坐标系到卫星本体坐标系的全部转换矩阵。

- 由于星敏感坐标系测量的是恒星方向矢量在星测量坐标系下的矢量$V_{S}$。在仿真过程中我们是知道实际的惯性系到本体系的坐标转换矩阵$C_{ib}$，同时我们也知道星敏感坐标系相对于本体坐标系的坐标转换矩阵$C_{sb}$,也就是：
  $C_{bi}=C_{bo}C_{oi}$

- 因此最终的星敏感器仿真测量值输出路线图如下：
  
  <img title="" src="file:///C:/Users/peng/AppData/Roaming/marktext/images/2026-06-16-00-49-30-image.png" alt="" data-align="center">
  
  这里简要叙述一下过程：
  
  - 随意假设一对恒星的方向矢量：$V_i^1=\begin{bmatrix}1&2&3\end{bmatrix}^T,V_i^2=\begin{bmatrix}1&1&-1\end{bmatrix}^T$
  
  - 前向计算出真实的星敏感器测量矢量：$V_s=C_{sb}C_{bi}V_i$
  
  - 反向计算出本体坐标系下的测量方向矢量：$\tilde V_{b}=C_{bs}\tilde{V}_{s}=C_{bs}(V_{s}+\delta V_{s})$
  
  - 需要注意的是，星敏感坐标系下的测量矢量，需要在原有计算下添加误差量，具体量值如前文所示，**本次实验所有误差符合0均值正态分布**。
  
  - 进而使用$\tilde V_{b}$与$V_i$双矢量定姿获得初始的本体坐标系相对于惯性系的转换

#### 陀螺仪测量获得状态转移

- 陀螺仪的测量数据是**本体系相对于惯性系在本体系下的测量角速度矢量**。使用陀螺仪是为了获得**本体系到惯性系**的姿态矩阵：$\mathbf{C}_{i\leftarrow b}$

##### 仿真值输出策略

- 当前轨道坐标系定义是：$\hat{x}_o:\text{横向/速度方向},\qquad
  \hat{y}_o:\text{负轨道法线方向},\qquad
  \hat{z}_o:\text{径向向内，指向地心}$

- 对二体轨道，轨道坐标系的角速度大小为：
  
  $\omega_o=\dot{u}=\frac{\|\mathbf{h}_i\|}{\|\mathbf{r}_i\|^2}$
  
  其中 $u=\omega+f$是纬度幅角。

- 角速度方向沿轨道角动量方向：
  $\boldsymbol{\omega}_{io}^i=\frac{\mathbf{h}_i}{\|\mathbf{r}_i\|^2}$
  
  需要注意的是：定义的$ \hat{y}_o$是**负轨道法线方向**，所以该角速度在轨道坐标系下为：
  
  $\omega_{io}^o=\begin{bmatrix}0\\-\omega_o\\0\end{bmatrix}=\begin{bmatrix}0\\-\frac{\|\mathbf{h}_i\|}{\|\mathbf{r}_i\|^2}\\0\end{bmatrix}$
  
  也就是说，轨道系相对于惯性系主要绕自身负$y_o$轴转动。

- **航天器本体系相对轨道系固定**，也就是：$\mathbf{C}_{o\leftarrow b}=\text{常值}$

- 则本体系相对于惯性系的角速度就是轨道系角速度换到本体系下：
  $\omega_{ib}^b=\mathbf{C}_{b\leftarrow o}\omega_{io}^o$

- 陀螺理想测量值就是：
  $\boldsymbol{\omega}_m^b=\begin{bmatrix}0\\-\frac{\|\mathbf{h}_i\|}{\|\mathbf{r}_i\|^2}\\0\end{bmatrix}$

- **加入陀螺测量噪声**，前文给的陀螺角速度误差为$\sigma_g=4.85\times10^{-9}\mathrm{rad/s}$，可则模拟陀螺输出：
  $\omega_{gyro}^{b}=\omega_{ib}^{b}+\eta_{g}\\\eta_{g}\sim\mathcal{N}\left(\mathbf{0},\sigma_{g}^{2}\mathbf{I}_{3}\right)$

#### 地球敏感器的仿真与定姿

- 已知地球敏感器的测量原理
  
  $\theta=\frac{1}{2}(\Delta_1+\Delta_3)=\frac{1}{2}(\Delta_2+\Delta_3)\\\varphi=\frac{1}{2}(\Delta_2-\Delta_1)=\frac{1}{2}(\Delta_3-\Delta_4)$

- 也就是说，地球敏感器可以直接测量出本体坐标系相对于轨道坐标系的滚动角与俯仰角。

- 那么仿真时，是需要对已知的真实滚动角与俯仰角添加误差系数作为仿真输出即可。

- 定姿过程中，需要根据有误差的仿真输出，计算所测得的滚动角与俯仰角 和 本体坐标系相对于轨道坐标系的姿态向量的残差，并按照下面的卡尔曼滤波步骤进行更新即可。

#### 卡尔曼滤波计算方法

##### 陀螺仪测量模型

- 星上陀螺通常测的是卫星本体系相对于惯性系的角速度，并表达在本体系中——$\omega_{ib}^{b}$
  
  $\boldsymbol{\omega}_m=\boldsymbol{\omega}_{ib}^b+\boldsymbol{\eta}_g$
  
  这里你暂时不考虑零偏，所以没有$bias$项。

- 给定陀螺精度：
  
  $\begin{array}{ll}0.001\frac{\mathrm{deg}}{\mathrm{h}}=\frac{0.001}{3600}\frac{\mathrm{deg}}{\mathrm{s}}\approx2.78\times10^{-7}\mathrm{deg/s}=4.85\times10^{-9}\mathrm{rad/s}\end{array}$

- 若采样频率为$50Hz$，采样周期则为$0.02s$，每一步角增量误差近似为：
  $\sigma_{\Delta\theta}=\sigma_\omega\Delta t=4.85\times10^{-9}\times0.02=9.70\times10^{-11}\mathrm{~rad}$

- 因此过程噪声可取：$\mathbf{Q}=\sigma_{\Delta\theta}^2\mathbf{I}_3$

##### 姿态递推

- 用四元数$\mathbf{q}_{i \leftarrow b}$表示姿态并由陀螺角速度递推：
  
  $\\ \Delta \boldsymbol{\theta}=\boldsymbol{\omega}_m \Delta t$

- 构造小转角四元数并更新（这里 (-) 表示预测值，(+)表示星敏感器修正后的值）：
  
  $\Delta\mathbf{q}\approx\begin{bmatrix}1\\\frac{1}{2}\Delta\boldsymbol{\theta}\end{bmatrix}$
  
  $\hat{\mathbf{q}}_{k+1}^-=\hat{\mathbf{q}}_k^+\otimes\Delta\mathbf{q}$

- 归一化之后为：$\mathbf{\hat{q}}_{k+1}^-=\frac{\mathbf{\hat{q}}_{k+1}^-}{\|\mathbf{\hat{q}}_{k+1}^-\|}$

##### 星敏感器测量模型

- 星敏感器可以通过双矢量定姿得到一个绝对姿态测量$\mathbf{q}_{s,k}$：
  
  $\mathbf{q}_{s,k}\approx\mathbf{q}_{i\leftarrow b,k}$

- 也就是本体系相对于惯性系的姿态,星敏感器测量误差可以写成小角度误差：
  
  $\delta\boldsymbol{\theta}_s\sim\mathcal{N}(0,\mathbf{R})$
  
  如果星敏感器姿态测量精度为 \($\sigma_s$\)，例如单位为 rad，则：
  
  $\mathbf{R}=\sigma_s^2\mathbf{I}_3$

##### 卡尔曼滤波更新

- 推荐使用误差状态卡尔曼滤波，状态不是完整四元数，而是小姿态误差：
  
  $\delta\boldsymbol{\theta}=\begin{bmatrix}\delta\phi\\\delta\theta\\\delta\psi\end{bmatrix}$

- 预测协方差(这里F矩阵不确定)：
  
  $\mathbf{P}_{k+1}^-=\mathbf{F}_k\mathbf{P}_k^+\mathbf{F}_k^T+\mathbf{Q}_k$

- 当星敏感器给出姿态测量 $\mathbf{q}_{s,k}$时，计算测量残差四元数：
  $\delta\mathbf{q}=\mathbf{q}_{s,k}\otimes\left(\mathbf{\hat{q}}_k^-\right)^{-1}\\\delta\mathbf{q}=\begin{bmatrix}\delta q_0\\\delta\mathbf{q}_v\end{bmatrix}$

- 将测量残差四元素转换为欧拉角，则构建测量方程：
  $\mathbf{z}_k=\delta\boldsymbol{\theta}_k+\mathbf{v}_k\\\text{其中：}\mathbf{H}=\mathbf{I}_3$

- 之后便可以使用卡尔曼滤波的更新式估计欧拉姿态角，然后再转换成四元素（此处省略）
