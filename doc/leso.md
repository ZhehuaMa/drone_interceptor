# 单目无 GNSS 高速无人机拦截导引控制研发方案
**—— 基于陀螺解耦视线滤波、三阶扩张状态观测器 (LESO) 与偏航锁定通道**

---

## 1. 研发背景与设计目标

### 1.1 硬件与传感器边界条件
本方案面向搭载 **RK3576** 异构计算平台的高速拦截无人机（重点针对大推重比四旋翼/倾转旋翼拦截机），系统处于严格的受限感知环境：
* **视觉传感器**：捷联式（固联机身）单目全局快门相机，输出帧率 $30\text{ Hz} \sim 60\text{ Hz}$，运行于 RK3576 NPU 的目标检测与跟踪算法输出目标边界框（Bounding Box）像素信息 $[u, v, w, h]^T$，存在 $30\text{ ms} \sim 50\text{ ms}$ 的图像采集与推理延迟，且边界框中心与尺寸存在像素级高频抖动。
* **惯性测量单元 (IMU)**：廉价消费级/工业级 MEMS IMU（陀螺仪输出角速度 $\boldsymbol{\omega}_B$，加速度计输出比力 $\mathbf{f}_B$），采样率 $500\text{ Hz} \sim 1000\text{ Hz}$。受零偏不稳定性限制，**严禁对加速度进行长时间二次积分获取绝对水平速度与位置**。
* **气压高度计**：仅提供低频垂直高度 $h_{baro}$ 与垂直升降率阻尼参考。
* **外部定位**：**无 GNSS、无光流、无外部动捕/UWB、无雷达/激光测距**。绝对距离 $R$ 与接近速度 $V_c$ 均不可直接测量。

### 1.2 核心攻关痛点
1. **姿态-像素强耦合（寄生回路）**：单目相机与机体固联，当拦截机通过俯仰（Pitch）或横滚（Roll）产生机动加速度时，机身旋转会导致目标在图像平面内剧烈移动。传统像素差分比例导引（PNG）会将“自身姿态旋转”误判为“目标机动”，引发高频正反馈发散。
2. **深度不可观与微分噪声爆炸**：缺乏绝对距离 $R$ 和接近速度 $V_c$；若直接对含有抖动噪声的像素坐标求导计算视线角速度 $\dot{\lambda}$，噪声会被大幅放大，导致舵面/电机指令饱和。
3. **高机动目标相位滞后**：经典 PNG 仅对视线角速度做被动比例响应，面对大过载变向目标时存在固有滞后。
4. **单目相机视场角 (FOV) 丢失**：高速大过载机动时，目标极易飞出单目相机水平或垂直视场边界，导致拦截任务彻底失败。

### 1.3 第一阶段研发性能指标
* **导引解算帧率**：在 RK3576 Cortex-A72 单核上达到 $500\text{ Hz}$（与 IMU 同步），单步计算耗时 $\le 0.05\text{ ms}$。
* **姿态去旋解耦精度**：机体以 $\pm 150^\circ/\text{s}$ 角速度做俯仰/横滚机动时，伪视线角速度抑制比 $\ge 20\text{ dB}$。
* **视场锁定能力**：在拦截全程中，目标水平视线偏角控制在相机中心 $\pm 10^\circ$ 以内。

---

## 2. 系统总体架构与多速率数据流

系统在 RK3576 上采用**双线程异步耦合架构**：NPU 视觉线程以 $30\text{ Hz} \sim 60\text{ Hz}$ 异步运行，控制与观测主线程在 Cortex-A72 核心上以 $500\text{ Hz}$ 硬实时运行。

```
[单目相机 30~60Hz] ---> [RK3576 NPU 检测跟踪] ---> BBox [u, v, w, h, t_cam]
                                                          |
                                                          v
[廉价IMU 500Hz] ------> [姿态解算 & RingBuffer] ---> [时间戳对齐与陀螺去旋投影]
  (w_B, f_B)                     |                        |
      |                          |                        v
      |                          |            虚拟稳定系视线角 (lambda_az, lambda_el)
      |                          |            与归一化视觉尺度 s
      |                          v                        |
      |                 [视线法向比力投影 a_M]            +------------------+
      |                          |                        |                  |
      |                          v                        v                  v
      |                 [500Hz 多速率三阶 LESO 观测器] <--+       [视觉膨胀率滤波器]
      |                          |                                           |
      |             输出: 滤波视线角速度 d_lambda,                           |
      |                   目标机动总扰动 d_hat                  输出: 剩余时间倒数 eta_hat
      |                          |                                           |
      |                          +---------------------+---------------------+
      |                                                |
      v                                                v
[机体系角速度闭环] <---- [三通道解耦控制器: 偏航锁定(Yaw) + 法向LESO-APN + 切向追击]
```

---

## 3. 坐标系定义与陀螺解耦虚拟稳定系投影

为了在不依赖磁力计和 GNSS 的前提下彻底剥离机身旋转对视觉像素的干扰，构建**虚拟惯性稳定系（Virtual Inertial / Level Frame, 简称 $V$ 系）**。

### 3.1 四大核心坐标系定义
1. **像素坐标系 ($I$ 系)**：左上角为原点，水平向右为 $u$，垂直向下为 $v$，检测框中心为 $(u, v)$，宽高为 $(w, h)$。
2. **相机坐标系 ($C$ 系)**：光心为原点，光轴向前为 $Z_C$，水平向右为 $X_C$，垂直向下为 $Y_C$。
3. **机体坐标系 ($B$ 系，前右下 FRD)**：重心为原点，$X_B$ 沿机头向前，$Y_B$ 向右，$Z_B$ 向下。相机到机体的固定外参旋转矩阵为 $\mathbf{R}_C^B$（由结构安装角标定）。
4. **虚拟水平稳定系 ($V$ 系，局部北东地 NED)**：原点与机体光心瞬时重合，但**坐标轴姿态相对惯性空间保持水平稳定**：
   * $Z_V$ 轴严格沿着重力加速度方向指向地面（由 IMU 互补滤波/Mahony 滤波器通过重力矢量精确可观，滚转角 $\phi$ 与俯仰角 $\theta$ 无累积漂移）；
   * $X_V$ 轴为拦截模式激活瞬间机头水平朝向，后续仅由陀螺仪纯积分更新偏航角 $\psi_{gyro}$（无须磁力计绝对北向，拦截过程通常仅持续 $3\text{ s} \sim 10\text{ s}$，陀螺偏航漂移在 $0.1^\circ$ 量级，完全可忽略）。

### 3.2 机体系视线向量解算
设相机内参矩阵为 $\mathbf{K} = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix}$。去畸变后的归一化图像平面坐标 $(\bar{u}, \bar{v})$ 为：
$$\bar{u} = \frac{u - c_x}{f_x}, \quad \bar{v} = \frac{v - c_y}{f_y}$$

目标在相机系下的单位视线向量 $\mathbf{q}_C$ 为：
$$\mathbf{q}_C = \frac{1}{\sqrt{\bar{u}^2 + \bar{v}^2 + 1}} \begin{bmatrix} \bar{u} \\ \bar{v} \\ 1 \end{bmatrix}$$

转换至机体系下的单位视线向量 $\mathbf{q}_B$：
$$\mathbf{q}_B = \mathbf{R}_C^B \mathbf{q}_C = \begin{bmatrix} q_{Bx} & q_{By} & q_{Bz} \end{bmatrix}^T$$

### 3.3 陀螺去旋投影（核心解耦步骤）
设当前时刻由 IMU 姿态四元数计算出的机体到虚拟稳定系的旋转矩阵为 $\mathbf{R}_B^V(\phi, \theta, \psi_{gyro})$：
$$\mathbf{q}_V = \mathbf{R}_B^V \mathbf{q}_B = \begin{bmatrix} q_{Vx} \\ q_{Vy} \\ q_{Vz} \end{bmatrix}$$

由此定义虚拟稳定系下**与机体姿态晃动完全解耦**的视线方位角 $\lambda_{az}$ 与视线高低角 $\lambda_{el}$：
$$\lambda_{az} = \text{atan2}(q_{Vy}, q_{Vx})$$
$$\lambda_{el} = -\text{asin}(q_{Vz})$$

> **物理意义验证**：当目标静止、无人机原地剧烈点头（俯仰角 $\theta$ 变化）时，$\mathbf{q}_B$ 随像素移动而改变，但 $\mathbf{R}_B^V$ 同步反向改变，二者相乘得到的 $\mathbf{q}_V$ 以及 $(\lambda_{az}, \lambda_{el})$ 保持恒定不变，从根源上切断了姿态-视觉寄生回路。

---

## 4. 视觉延迟补偿机制（Ring Buffer 时间戳对齐）

RK3576 进行图像 ISP 处理与 NPU 目标检测通常消耗 $\Delta t_{delay} \approx 30\text{ ms} \sim 50\text{ ms}$。若拿当前时刻 $t_{now}$ 的 IMU 姿态 $\mathbf{R}_B^V(t_{now})$ 去左乘 $t_{cam} = t_{now} - \Delta t_{delay}$ 时刻曝光的图像视线向量 $\mathbf{q}_B(t_{cam})$，在高速旋转下会产生高达 $5^\circ \sim 8^\circ$ 的错位耦合误差。

### 4.1 环形缓冲区 (Ring Buffer) 历史对齐
1. 在 $500\text{ Hz}$ 主线程中，开辟长度为 $N_{buf} = 100$（覆盖 $200\text{ ms}$ 历史）的环形队列，存储每个 IMU 周期的姿态矩阵、角速度与比力：
   $$\mathcal{B}_{imu}[k] = \{ t_k, \mathbf{R}_B^V(t_k), \boldsymbol{\omega}_B(t_k), \mathbf{f}_B(t_k) \}$$
2. 当视觉线程在 $t_{now}$ 输出一帧检测结果时，携带相机硬件曝光时间戳 $t_{cam}$。
3. 在 $\mathcal{B}_{imu}$ 中通过二分查找定位紧邻 $t_{cam}$ 的前后两帧 IMU 数据，对旋转矩阵进行球面线性插值（SLERP）得到精确的 $\mathbf{R}_B^V(t_{cam})$。
4. 使用对齐后的历史姿态计算 $t_{cam}$ 时刻的真实解耦视线角：
   $$\mathbf{q}_V(t_{cam}) = \mathbf{R}_B^V(t_{cam}) \mathbf{R}_C^B \mathbf{q}_C(t_{cam})$$

---

## 5. 视觉膨胀率（$\tau$-导引）无测距剩余时间估计

在无雷达、无双目、未知目标真实物理尺寸 $L_{target}$ 的条件下，利用边界框视觉尺度的光学膨胀率估计剩余飞行时间倒数 $\eta = \frac{1}{t_{go}}$。

### 5.1 抗旋转尺度特征构造
为降低目标自身姿态变化或长宽比变化带来的波动，定义无量纲视觉特征角尺度 $s$（单位：弧度）：
$$s = \sqrt{\frac{w \cdot h}{f_x \cdot f_y}}$$

根据小孔成像几何关系，当距离 $R$ 远大于目标尺寸时：
$$s(t) \approx \frac{L_{eq}}{R(t)}$$
其中 $L_{eq}$ 为目标等效特征尺寸（未知常数）。对时间求导并除以 $s(t)$，未知常数 $L_{eq}$ 被严格消去：
$$\eta(t) \triangleq \frac{\dot{s}(t)}{s(t)} = -\frac{\dot{R}(t)}{R(t)} = \frac{V_c(t)}{R(t)} = \frac{1}{t_{go}(t)}$$

### 5.2 尺度膨胀率 $\alpha-\beta$ 滤波与安全钳位
由于检测框宽高 $(w, h)$ 存在像素级闪烁噪声，严禁直接差分计算 $\dot{s}$。设计对数尺度空间 $\xi = \ln(s)$ 的卡尔曼/$\alpha-\beta$ 滤波器（因为 $\dot{\xi} = \frac{\dot{s}}{s} = \eta$，将除法转化为线性导数估计）：
* 状态量：$\mathbf{z}_k = \begin{bmatrix} \hat{\xi}_k & \hat{\eta}_k \end{bmatrix}^T$
* 预测步（每帧视觉到达时，步长 $\Delta t_v = t_{cam,k} - t_{cam,k-1}$）：
  $$\hat{\xi}_{k|k-1} = \hat{\xi}_{k-1} + \hat{\eta}_{k-1} \Delta t_v$$
  $$\hat{\eta}_{k|k-1} = \hat{\eta}_{k-1}$$
* 更新步（设观测残差 $r_s = \ln(s_k) - \hat{\xi}_{k|k-1}$）：
  $$\hat{\xi}_k = \hat{\xi}_{k|k-1} + \alpha_s r_s$$
  $$\hat{\eta}_k = \hat{\eta}_{k|k-1} + \frac{\beta_s}{\Delta t_v} r_s$$
* **物理边界钳位（防止远距离噪声导致负值或末段除零爆炸）**：
  $$\hat{\eta}_{clamped} = \text{clip}(\hat{\eta}_k, \eta_{\min}, \eta_{\max})$$
  工程典型参数取 $\eta_{\min} = 0.25\text{ s}^{-1}$（对应最大 $t_{go} = 4.0\text{ s}$），$\eta_{\max} = 10.0\text{ s}^{-1}$（对应最小 $t_{go} = 0.1\text{ s}$）。

---

## 6. 视线空间多速率三阶 LESO 观测器设计

为了在不依赖目标三维坐标的情况下同时完成**视线角速度去噪滤波**与**目标未知机动加速度实时估计**，在方位（Azimuth）和高低（Elevation）两个正交平面分别构建运行于 $500\text{ Hz}$ 的三阶线性扩张状态观测器（LESO）。

### 6.1 视线空间动力学建模
在虚拟稳定系 $V$ 中，以高低通道 $\lambda_{el}$（简记为 $\lambda$）为例，球面视线角二阶动力学方程为：
$$\ddot{\lambda} = -2\frac{\dot{R}}{R}\dot{\lambda} - \frac{1}{R}a_{M\perp} + \frac{1}{R}a_{T\perp}$$
代入视觉膨胀率 $\eta = -\frac{\dot{R}}{R}$，并定义基于视觉尺度 $s$ 的动态控制增益系数 $b_0(s) = \frac{s}{\hat{L}_{nom}}$（其中 $\hat{L}_{nom}$ 为预设标称目标尺寸，如 $0.5\text{ m}$；尺度 $s$ 越大代表距离越近，$b_0$ 线性增大）：
$$\ddot{\lambda} = -b_0(s) a_{M\perp} + \underbrace{2\hat{\eta}\dot{\lambda} + \frac{1}{R}a_{T\perp} + (\frac{1}{R} - b_0(s))a_{M\perp}}_{\text{总扰动 } d(t)}$$

其中：
* $a_{M\perp}$ 为**拦截机自身在视线法向上的真实加速度**，可直接由廉价 IMU 的三轴比力计 $\mathbf{f}_B$ 精确投影获得（无需积分，无漂移）：
  1. 计算虚拟稳定系下的比力加速度：$\mathbf{a}_M^V = \mathbf{R}_B^V \mathbf{f}_B + \begin{bmatrix} 0 & 0 & g \end{bmatrix}^T$；
  2. 构建视线正交基：
     * 视线单位向量：$\mathbf{e}_R = \begin{bmatrix} \cos\lambda_{el}\cos\lambda_{az} & \cos\lambda_{el}\sin\lambda_{az} & -\sin\lambda_{el} \end{bmatrix}^T$
     * 方位法向单位向量：$\mathbf{e}_{az} = \begin{bmatrix} -\sin\lambda_{az} & \cos\lambda_{az} & 0 \end{bmatrix}^T$
     * 高低法向单位向量：$\mathbf{e}_{el} = \begin{bmatrix} -\sin\lambda_{el}\cos\lambda_{az} & -\sin\lambda_{el}\sin\lambda_{az} & -\cos\lambda_{el} \end{bmatrix}^T$
  3. 投影得到两个通道的已知控制输入：
     $$a_{M,az} = \mathbf{a}_M^V \cdot \mathbf{e}_{az}, \quad a_{M,el} = \mathbf{a}_M^V \cdot \mathbf{e}_{el}$$
* $d(t)$ 为**集总扰动（Lumped Disturbance）**，包含了目标高机动加速度项 $\frac{a_{T\perp}}{R}$、距离耦合项以及尺度标定误差。

### 6.2 多速率预测-校正三阶 LESO 结构（解决 50Hz 视觉与 500Hz IMU 频率失配）
定义扩张状态向量 $\mathbf{x} = \begin{bmatrix} x_1 & x_2 & x_3 \end{bmatrix}^T = \begin{bmatrix} \lambda & \dot{\lambda} & d(t) \end{bmatrix}^T$。
如果直接将 $50\text{ Hz}$ 零阶保持的视觉观测角 $\lambda_{meas}$ 喂给 $500\text{ Hz}$ 的连续 LESO，会在每帧跳变沿激发出巨大的微分尖峰。因此采用**“500Hz IMU 驱动预测 + 视觉到达瞬时补偿延迟校正”**的多速率结构：

1. **500Hz 高频先验推进（每个 IMU 周期 $\Delta t_{imu} = 0.002\text{ s}$ 执行）**：
   利用 IMU 实测法向加速度 $a_{M\perp}$ 和当前估计的扰动 $\hat{x}_3$ 积分推进视线角与视线角速度，保证两帧图像之间状态平滑演进：
   $$\hat{x}_1(k|k-1) = \hat{x}_1(k-1) + \hat{x}_2(k-1)\Delta t_{imu}$$
   $$\hat{x}_2(k|k-1) = \hat{x}_2(k-1) + \left( \hat{x}_3(k-1) - b_0(s) a_{M\perp}(k) \right)\Delta t_{imu}$$
   $$\hat{x}_3(k|k-1) = \hat{x}_3(k-1)$$

2. **视觉测量到达时的后验校正与前向回放（当新图像帧解算出 $\lambda_{meas}(t_{cam})$ 时执行）**：
   设观测器带宽为 $\omega_o$（根据目标机动剧烈程度，通常取 $\omega_o \in [15, 35]\text{ rad/s}$），按极点配置法设置三阶观测器增益：
   $$\beta_1 = 3\omega_o, \quad \beta_2 = 3\omega_o^2, \quad \beta_3 = \omega_o^3$$
   * 计算相机曝光时刻 $t_{cam}$ 的新息残差（与缓冲区中 $t_{cam}$ 时刻的先验估计 $\hat{x}_1(t_{cam})$ 对齐）：
     $$e_{vis} = \lambda_{meas}(t_{cam}) - \hat{x}_1(t_{cam})$$
   * 按视觉帧间隔 $\Delta t_v$ 进行状态修正并补偿至当前时刻：
     $$\hat{x}_1 \leftarrow \hat{x}_1 + (1 - e^{-\beta_1 \Delta t_v}) e_{vis}$$
     $$\hat{x}_2 \leftarrow \hat{x}_2 + \beta_2 \Delta t_v e_{vis}$$
     $$\hat{x}_3 \leftarrow \text{clip}\left(\hat{x}_3 + \beta_3 \Delta t_v e_{vis}, -d_{\max}, d_{\max}\right)$$

---

## 7. 三通道解耦导引与偏航锁定控制律

针对单目四旋翼高速拦截构型，共有 4 个独立控制自由度（总推力 $T_{cmd}$ 与三轴机体角速度 $p_{cmd}, q_{cmd}, r_{cmd}$ 或姿态角）。我们将控制分解为**偏航视场锁定通道**、**视线法向抗机动导引通道**与**视线切向高速逼近通道**。

### 7.1 通道一：偏航锁定通道（Yaw-Locking，死锁水平 FOV）
四旋翼的偏航旋转（绕 $Z_B$ 轴）几乎不改变线加速度方向，但能直接改变单目相机的水平指向。因此，**将偏航通道专门用于消除目标在相机图像中的水平像素偏角**，使机头（及相机光轴水平分量）始终死死咬住目标，避免大横滚机动时目标飞出水平视野。

* 定义机体系水平视线偏角误差 $e_{yaw}$：
  $$e_{yaw} = \text{atan2}(q_{By}, q_{Bx}) \approx \bar{u}$$
* 引入 LESO 估计出的水平视线角速度 $\hat{\dot{\lambda}}_{az}$ 作为前馈，设计带前馈的偏航角速度指令 $r_{cmd}$（绕 $Z_B$ 轴角速度）：
  $$r_{cmd} = K_{p,yaw} e_{yaw} + K_{d,yaw} \dot{e}_{yaw} + \cos\theta \sec\phi \cdot \hat{\dot{\lambda}}_{az}$$
  其中 $K_{p,yaw} \in [4.0, 8.0]\text{ s}^{-1}$。该前馈项 $\hat{\dot{\lambda}}_{az}$ 的物理意义是：**当目标在惯性空间以角速度 $\hat{\dot{\lambda}}_{az}$ 横向移动时，机头立即以相同角速度同步旋转跟瞄，实现零稳态滞后锁死视野。**

### 7.2 通道二：视线法向 LESO-APN 复合导引通道
在消除机身旋转并由 LESO 实时观测出视线角速度 $\hat{x}_2 = \hat{\dot{\lambda}}$ 与目标机动集总扰动 $\hat{x}_3 = \hat{d}$ 后，设计高低（Elevation）与方位（Azimuth）两个法向通道的期望加速度指令：

$$a_{cmd,az} = \frac{1}{b_0(s)} \left[ N_{az} \hat{\eta}_{clamped} \hat{\dot{\lambda}}_{az} + \hat{d}_{az} + k_{nl} \cdot \text{tanh}\left(\frac{\hat{\dot{\lambda}}_{az}}{\delta}\right) \right]$$
$$a_{cmd,el} = \frac{1}{b_0(s)} \left[ N_{el} \hat{\eta}_{clamped} \hat{\dot{\lambda}}_{el} + \hat{d}_{el} + k_{nl} \cdot \text{tanh}\left(\frac{\hat{\dot{\lambda}}_{el}}{\delta}\right) \right]$$

**控制律三项拆解**：
1. **无测距比例导引主项** $\frac{N \hat{\eta} \hat{\dot{\lambda}}}{b_0(s)}$：注意 $\frac{\hat{\eta}}{b_0(s)} = \frac{V_c / R}{1 / R_{est}} \approx V_c \cdot \frac{R_{est}}{R}$，在数学上完美复现了经典 PNG 的 $N V_c \dot{\lambda}$，但**全程无需测量真实距离 $R$ 与真实接近速度 $V_c$**！导引比取 $N \in [3.5, 5.0]$。
2. **LESO 机动扰动直接前馈抵消项** $\frac{\hat{d}}{b_0(s)}$：将 LESO 观测到的目标机动加速度实时反相注入控制端，消除了传统 PNG 必须等视线角速度显著发散后才开始反应的相位滞后。
3. **平滑滑模鲁棒项** $k_{nl}\text{tanh}(\hat{\dot{\lambda}}/\delta)$：在拦截末段强力压制残余视线角速度至零，实现直接碰撞。

### 7.3 通道三：视线切向追击与垂直 FOV 保护通道
* 沿视线方向 $\mathbf{e}_R$ 施加恒定前向追击推力加速度 $a_{cmd,R}$：
  $$a_{cmd,R} = a_{pursuit,\max} \cdot \sigma(\theta_{FOV,\max} - |\text{atan}(\bar{v})|)$$
* **垂直视场角 (Vertical FOV) 耦合保护机制**：
  四旋翼向前加速必须低头（产生负俯仰角 $-\theta$），这会导致目标向相机画面上方边缘（$\bar{v} \to -\bar{v}_{\max}$）移动。当检测到 $|\bar{v}|$ 逼近垂直视场边界的 $80\%$ 时，平滑衰减前向追击加速度 $a_{cmd,R}$，优先保留法向拦截加速度 $a_{cmd,el}$ 与 $a_{cmd,az}$，防止目标从镜头上方丢失。

### 7.4 三维期望比力合成与飞控姿态/推力映射
将虚拟稳定系下的三轴期望加速度合成为总期望加速度向量 $\mathbf{a}_{cmd}^V$，并抵消重力加速度：
$$\mathbf{f}_{cmd}^V = a_{cmd,R}\mathbf{e}_R + a_{cmd,az}\mathbf{e}_{az} + a_{cmd,el}\mathbf{e}_{el} - \begin{bmatrix} 0 \\ 0 \\ g \end{bmatrix}$$

施加最大机体过载球面限幅（如 $\|\mathbf{f}_{cmd}^V\| \le 5.0 g$）后：
1. **期望总比力（油门推力指令）**：
   $$T_{cmd} = m \|\mathbf{f}_{cmd}^V\|$$
2. **期望机体 $Z_B$ 轴指向（推力方向单位向量）**：
   $$\mathbf{z}_{B,des}^V = -\frac{\mathbf{f}_{cmd}^V}{\|\mathbf{f}_{cmd}^V\|}$$
3. 结合偏航角 $\psi_{gyro}$ 与 $\mathbf{z}_{B,des}^V$ 即可通过几何姿态控制器（Geometric SO(3) Controller）解算出期望姿态四元数 $\mathbf{q}_{des}$ 及前馈机体角速度 $(p_{ff}, q_{ff}, r_{cmd})$，通过串口（MAVLink / 自定义高速协议，波特率 $\ge 921600$）以 $500\text{ Hz}$ 下发至底层飞控角速度环。

---

## 8. RK3576 工程实现架构与核心代码模板

### 8.1 RK3576 异构资源分配建议
* **Core 0 ~ 1 (Cortex-A53)**：运行 Linux 系统服务、日志记录、相机驱动采集（V4L2/MIPI-CSI）。
* **NPU (6 TOPS)** + **Core 4 (Cortex-A72)**：运行 YOLOv8n/v10n 检测器 + 轻量级卡尔曼/ByteTrack 跟踪器，输出带曝光时间戳的检测框。
* **Core 7 (Cortex-A72, 独占隔离核 `isolcpus=7`)**：设置 `SCHED_FIFO` 优先级 95，运行 **500Hz 陀螺解耦 + 多速率 LESO + 导引控制主循环**。

### 8.2 核心算法 C++17 模块参考实现

```cpp
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <deque>
#include <cmath>
#include <algorithm>

struct ImuSample {
    double timestamp;               // 秒 (s)
    Eigen::Quaterniond q_B_to_V;    // 机体到虚拟水平稳定系姿态四元数
    Eigen::Vector3d gyro_B;         // 机体系角速度 (rad/s)
    Eigen::Vector3d acc_B;          // 机体系比力计读数 (m/s^2)
};

struct VisionBBox {
    double timestamp;               // 相机硬件曝光时间戳 (s)
    double u, v, w, h;              // 像素坐标与宽高
    bool valid;
};

// 单通道多速率三阶线性扩张状态观测器 (LESO)
class MultiRateLESO3 {
public:
    double x1 = 0.0; // 估计视线角 lambda (rad)
    double x2 = 0.0; // 估计视线角速度 d_lambda (rad/s)
    double x3 = 0.0; // 估计目标机动集总扰动 d (rad/s^2)
    double wo = 22.0; // 观测器带宽 (rad/s)
    double d_max = 40.0;
    bool initialized = false;

    void reset(double init_lambda) {
        x1 = init_lambda;
        x2 = 0.0;
        x3 = 0.0;
        initialized = true;
    }

    // 500Hz 高频 IMU 预测步
    void predictImu(double dt_imu, double b0, double a_M_perp) {
        if (!initialized) return;
        x1 += x2 * dt_imu;
        x2 += (x3 - b0 * a_M_perp) * dt_imu;
    }

    // 30~60Hz 视觉到达校正步
    void correctVision(double lambda_meas, double lambda_pred_at_cam, double dt_vis) {
        if (!initialized) {
            reset(lambda_meas);
            return;
        }
        double err = lambda_meas - lambda_pred_at_cam;
        // 角度环绕处理 (-pi, pi]
        while (err > M_PI) err -= 2.0 * M_PI;
        while (err < -M_PI) err += 2.0 * M_PI;

        double b1 = 3.0 * wo;
        double b2 = 3.0 * wo * wo;
        double b3 = wo * wo * wo;

        x1 += (1.0 - std::exp(-b1 * dt_vis)) * err;
        x2 += b2 * dt_vis * err;
        x3 = std::clamp(x3 + b3 * dt_vis * err, -d_max, d_max);
    }
};

// 陀螺解耦 + LESO + 偏航锁定导引核心类
class MonocularLesoGuidance {
public:
    Eigen::Matrix3d R_C_to_B;
    double fx = 600.0, fy = 600.0, cx = 320.0, cy = 240.0;
    double L_nom = 0.45;       // 标称目标特征尺寸 (m)
    double N_az = 4.0, N_el = 4.2;
    double kp_yaw = 5.5;

    MultiRateLESO3 leso_az, leso_el;
    std::deque<ImuSample> imu_buffer;

    // 视觉膨胀率状态
    double xi_hat = -2.5;      // ln(s)
    double eta_hat = 0.5;      // 1 / t_go (s^-1)
    double current_s = 0.08;
    double last_vis_time = -1.0;
    double latest_u_norm = 0.0, latest_v_norm = 0.0;

    // 1. 500Hz IMU 入队与高频预测更新
    void stepImu500Hz(const ImuSample& imu, double dt_imu,
                      Eigen::Vector3d& out_acc_cmd_V, double& out_yaw_rate_cmd) {
        imu_buffer.push_back(imu);
        if (imu_buffer.size() > 120) imu_buffer.pop_front();

        // 计算虚拟稳定系下的机体实际比力加速度
        Eigen::Matrix3d R_B_to_V = imu.q_B_to_V.toRotationMatrix();
        Eigen::Vector3d g_V(0.0, 0.0, 9.81);
        Eigen::Vector3d a_M_V = R_B_to_V * imu.acc_B + g_V;

        // 构建当前视线正交基
        double az = leso_az.x1, el = leso_el.x1;
        Eigen::Vector3d e_R(std::cos(el)*std::cos(az), std::cos(el)*std::sin(az), -std::sin(el));
        Eigen::Vector3d e_az(-std::sin(az), std::cos(az), 0.0);
        Eigen::Vector3d e_el(-std::sin(el)*std::cos(az), -std::sin(el)*std::sin(az), -std::cos(el));

        double a_M_az = a_M_V.dot(e_az);
        double a_M_el = a_M_V.dot(e_el);
        double b0 = std::clamp(current_s / L_nom, 0.02, 2.0);

        // 500Hz LESO 预测推进
        leso_az.predictImu(dt_imu, b0, a_M_az);
        leso_el.predictImu(dt_imu, b0, a_M_el);

        // 计算三通道导引律
        double eta_c = std::clamp(eta_hat, 0.25, 10.0);
        double a_cmd_az = (N_az * eta_c * leso_az.x2 + leso_az.x3 + 0.5 * std::tanh(leso_az.x2 / 0.05)) / b0;
        double a_cmd_el = (N_el * eta_c * leso_el.x2 + leso_el.x3 + 0.5 * std::tanh(leso_el.x2 / 0.05)) / b0;

        // 切向追击加速度（带垂直 FOV 边界保护）
        double fov_margin = std::clamp(1.0 - std::abs(latest_v_norm) / 0.65, 0.1, 1.0);
        double a_cmd_R = 15.0 * fov_margin;

        out_acc_cmd_V = a_cmd_R * e_R + a_cmd_az * e_az + a_cmd_el * e_el;
        out_yaw_rate_cmd = kp_yaw * latest_u_norm + leso_az.x2;
    }

    // 2. 视觉检测帧到达时执行陀螺去旋与多速率校正
    void updateVisionFrame(const VisionBBox& box) {
        if (!box.valid || imu_buffer.empty()) return;

        // 查找匹配时间戳 t_cam 的历史 IMU 姿态
        ImuSample matched_imu = imu_buffer.front();
        for (const auto& s : imu_buffer) {
            if (s.timestamp <= box.timestamp) matched_imu = s;
            else break;
        }

        latest_u_norm = (box.u - cx) / fx;
        latest_v_norm = (box.v - cy) / fy;
        Eigen::Vector3d q_C(latest_u_norm, latest_v_norm, 1.0);
        q_C.normalize();

        // 陀螺去旋投影至虚拟稳定系
        Eigen::Vector3d q_B = R_C_to_B * q_C;
        Eigen::Vector3d q_V = matched_imu.q_B_to_V.toRotationMatrix() * q_B;

        double lambda_az_meas = std::atan2(q_V.y(), q_V.x());
        double lambda_el_meas = -std::asin(std::clamp(q_V.z(), -1.0, 1.0));

        double dt_vis = (last_vis_time > 0.0) ? std::clamp(box.timestamp - last_vis_time, 0.005, 0.1) : 0.02;
        last_vis_time = box.timestamp;

        // 更新视觉膨胀率 eta = ds / s
        current_s = std::sqrt((box.w * box.h) / (fx * fy));
        double xi_meas = std::log(std::max(current_s, 1e-4));
        double xi_pred = xi_hat + eta_hat * dt_vis;
        double r_xi = xi_meas - xi_pred;
        xi_hat = xi_pred + 0.35 * r_xi;
        eta_hat = eta_hat + (0.08 / dt_vis) * r_xi;

        // 执行 LESO 观测校正（补偿曝光到当前时刻的传输延迟 dt_delay）
        double dt_delay = std::clamp(imu_buffer.back().timestamp - box.timestamp, 0.0, 0.08);
        double az_at_cam = leso_az.x1 - leso_az.x2 * dt_delay;
        double el_at_cam = leso_el.x1 - leso_el.x2 * dt_delay;

        leso_az.correctVision(lambda_az_meas, az_at_cam, dt_vis);
        leso_el.correctVision(lambda_el_meas, el_at_cam, dt_vis);
    }
};
```

---

## 9. 联调与实飞分步验证指南

在实际外场测试中，切忌直接开启全通道高速拦截。必须严格按照以下 4 个阶段逐级解耦标定：

### 阶段一：地面手持摇晃去旋测试（最关键一步！）
* **测试方法**：将靶标静止放置在机身前方 $5\text{ m}$ 处，不启动电机，手持无人机以 $\pm 30^\circ$ 幅度快速做俯仰（点头）、横滚（摇摆）和偏航动作。
* **合格判据**：观察上位机波形，像素坐标 $(u,v)$ 大幅正弦波动，但解算出的虚拟稳定系视线角 $(\lambda_{az}, \lambda_{el})$ 必须接近一条直线（波动 $\le 1.5^\circ$），且 LESO 输出的视线角速度 $|\hat{\dot{\lambda}}| \le 0.05\text{ rad/s}$。
* **异常排查**：
  * 若机身低头时 $\lambda_{el}$ 同相或反相大幅波动 $\to$ 检查相机内参焦距 $f_x, f_y$ 及安装外参矩阵 $\mathbf{R}_C^B$ 的正负号；
  * 若仅在快速摇晃过零点时出现尖峰波动 $\to$ 说明视觉曝光时间戳延迟 $\Delta t_{delay}$ 补偿不足，以 $5\text{ ms}$ 为步长微调延迟参数直至相位完全重合。

### 阶段二：空中悬停偏航锁定与靶标机动观测测试
* **测试方法**：将前向追击加速度 $a_{cmd,R}$ 和法向加速度指令置零，仅开启**偏航锁定通道 $r_{cmd}$**。无人机空中定高悬停，人工手持靶标或操控靶机在前方左右晃动。
* **合格判据**：拦截机机头能紧咬靶标快速转动，水平像素偏角 $|\bar{u}|$ 始终收敛在图像中心附近；同时观察 LESO 输出的集总扰动 $\hat{d}_{az}$ 曲线，应能清晰无滞后地反映靶标左右加减速的拐点。

### 阶段三：固定/匀速靶标纯比例导引测试
* **测试方法**：暂时将 LESO 扰动前馈项 $\hat{d}$ 权重乘以 $0$（退化为带陀螺解耦与膨胀率估计的平滑 PNG），设置较低的追击加速度 $a_{cmd,R} = 4.0\text{ m/s}^2$，对悬停或匀速直线飞行的靶机进行拦截。
* **合格判据**：确认控制极性正确，视觉膨胀率 $\hat{\eta}$ 在接近过程中单调递增，无末端发散震荡。

### 阶段四：高机动靶标全状态 LESO-APN 闭环拦截
* **测试方法**：逐步将 LESO 带宽 $\omega_o$ 从 $12\text{ rad/s}$ 上调至 $25\text{ rad/s}$，开启扰动前馈项 $\hat{d}$。
* **调参口诀**：
  * 若靶机急转弯时拦截机反应偏慢 $\to$ 增大 LESO 带宽 $\omega_o$ 或适当调小标称尺寸 $L_{nom}$（等效增大增益）；
  * 若拦截机机身出现高频抽动 $\to$ 说明检测框噪声穿透了观测器，适当降低 $\omega_o$ 并检查机体 IMU 减震海绵与软件二阶巴特沃斯低通滤波（截止频率建议设为 $30\text{ Hz}$）。
---

# v2 实现修订(2026-11-19,实现定案 — 对齐已验证 IMM-UKF 约定)

本节为 leso.md 原方案经三轮验证(对抗数学审查 + 纯 Python 闭环 + C++ harness + AirSim 实飞)后的**实现修订**。凡与原文冲突处以本节为准；坐标系、相机/云台链、量测管线全部对齐仓库中**正确性已经验证**的 IMM-UKF 设定。

## V2.1 坐标系与云台(替代原文 §3)

* **世界系 = 现有 ENU 世界系 G**(z 轴向上),不另建 NED 虚拟稳定系。FC 姿态(IMU)即世界系姿态,FC↔AirSim 偏航差实测 ~2°(发射器对准保证)。
* **相机链完全复用 IMM-UKF 的已验证路径**: `/fpv/gimbal` q_C_W(FLU→RDF 入口转换)、`camera_pose_history` 时间戳环+SLERP 曝光时刻对齐、`pixel_to_los_nav` 像素→世界射线。云台运动在 q_C_W 中如实体现,解耦对捷联/云台两种安装天然成立。
* **ENU 视线角与基底**(右手系,单测含不变性断言): λ_az=atan2(q_y,q_x), λ_el=**+**asin(q_z)(正上); ê_R=[ce·ca, ce·sa, **+se**], ê_az=[−sa, ca, 0], ê_el=[−se·ca, −se·sa, **+ce**],ê_az×ê_el=ê_R。原文 NED 基底(z 分量取负、左手系)照抄会镜像俯仰通道——已列为已关闭风险。
* 比力投影: a_world = R_b2n·f_B − [0,0,g](复用 imu_callback 现有算式;原文 +[0,0,g] 为 NED 形式)。

## V2.2 观测器(替代原文 §6.2 的批式校正)

* **极点匹配单次校正**(每帧一次): x += K·e, K=[1−m³, 3(1−m)²(1+m)/2T, (1−m)³/T²], m=e^(−ω_o·T), T=帧间隔。全部离散误差特征值精确落在 m(数值验证 1e-5),任意丢帧间隔无条件稳定。原文 b·T 批式增益过热 2.76×/3.29×,ω_o>25.5@30Hz 离散发散。
* **配套防护**(全部实测必要): 新息自适应门(10σ, 测量噪声+x₂ 漂移);间隔>0.3s 直接 reset;连拒 3 帧软复位;每帧状态跳变硬帽(Δx₂≤0.35rad/s, Δx₃≤1.5rad/s²);测量噪声调速器(|e| EMA 比例缩放增益);**发射检疫**(任务起点 ~2.5s 内接受帧但冻结观测器——俯冲翻滚段 ±0.9rad/0.4s 检测离群曾 0.6s 内打满 x₂)。
* **量测源双模式**: ① 原始解耦角(默认,harness);② `leso.use_estimator_los`——**IMM-UKF 滤波后 r_est 的方位/高低**(AirSim 部署剖面)。部署检测器 λ_az 帧间噪声实测 24.7°/max 359°(bbox u 抖 268px),固定增益观测器难以直接消化;UKF 的 IMM 似然+25px² 像素模型正是其克星,LESO 回归其真正增量(干净 λ̇ 微分 + d̂ 前置)。前置链: 尺寸中值预滤(5 点)+ 角度 Hampel 直通+替换(3.5σ_MAD;纯中值给快 LOS 加 66ms 滞后,已实测排除)。

## V2.3 η 滤波(修订原文 §5.2)

* [ξ,η] 对数域稳态 Kalman;**η 预测 η̇=η²**(常速逼近精确式;CV 预测中段低估 30-50%,实测是最大单项改进——8m/s 轨道 1/5→5/5)。
* **测量噪声乘性模型**: r=(σ_px/size)²+σ_frac²,σ_frac≈0.15(部署跟踪器过界抖动 ±15-25%,实测 107.9→133→120px;纯像素模型低估 ~5× → η̂ 剪裁钉死下限 → PN 前置饿死)。

## V2.4 控制分配(替代原文 §7)

* **复用现有验证尾段**(倾角帽/推力方位预算/EMA/slew/双通道速率律/垂直优先油门),弃原文 §7.4 矢量分配(T=m|f| 在倾角帽下垂直过爬 +3.5m/s²——历史 brake-climb 失效类)。
* 法向通道: a = (N·min(η,η_cap)·x₂_ctrl + d̂前馈 + k_nl·tanh)/b₀,N 按 |λ̇| 调度(慢视线高 N 精确前置/快视线低 N 保稳定);b₀=s/L_nom(尺寸无尺度距离代理);η 键近距衰减;b₀ 键远距权限斜坡;cos²(el) 天顶守卫。**d̂ 前馈默认关闭**(滞后反相净负)。
* 偏航锁定: ω_z += K_yaw·wrap(az_los−az_bore) + 成形后 x₂_az 前馈(EMA+帽;部署剖面暂 P-only)。
* **轴向穿透**(轨道目标关键): 轨道目标末段 λ̇ 物理上 ≥ v_⊥/r(~0.31rad/s),任何瞬时 λ̇ 门控的速度地板都会失活 → 图像帽把闭合速度刹到失速(实测完美瞄准下径向 miss 5.48m, Vc 15.5→−0.7)。部署剖面: 视觉帽地板 11m/s + 增益按检测器等效宽度校准 + λ̇ 门放宽 0.6。
* **宽度确定性**: 单目 w_est 收敛方差(实测 0.56↔0.81,3× r_est 尺度误差→末段门早刹)是运行间方差根因;已知尺寸目标用 freeze_width(台架已验证机制)按**检测器等效宽度**冻结。

## V2.5 分阶段验证对照原文 §9

阶段一(去旋)已超额闭环: 静止目标±30°摇晃 **177.6dB 抑制**(指标≥20dB),|λ̇|<0.0001。阶段三/四由 ROS harness(理想检测)与 AirSim(部署检测)双轨承担: harness 下 maneuvering 0.18m / orbit_5 0.13m / orbit_8 0.47m 全命中(优于基线);AirSim 下与基线同级命中(0.68-0.95m 命中轮),方差受检测器角度质量与到达几何支配——根治路径(检测器置信度输出/新息自适应 Kalman)见 dev_plan。
