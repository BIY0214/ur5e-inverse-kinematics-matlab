# UR5e机械臂逆运动学（MATLAB）

利用已有的末端位姿与关节角样本，为UR5e机械臂选择起始关节角，再通过阻尼最小二乘法修正，使末端位置和朝向达到指定要求。

本项目为《数据科学与计算智能（MATLAB）》课程研究项目，作者：BIY。

![两种起始方式下机械臂的初始与最终状态](arm_ik/figures/case_configurations.png)

## 研究问题

在抓取、装配和位姿调整中，已知夹爪需要到达的位置与朝向，需要求出六个关节的角度。迭代计算需要先给定起始角度，本项目研究能否利用已有样本选择更合适的起点，提高求解成功率并减少后续计算。

## 方法

```text
输入目标位置与朝向
        ↓
比较目标与样本的位姿距离
        ↓
选取最近的一条样本，返回六个起始关节角
        ↓
阻尼最小二乘迭代修正
        ↓
同时检查位置误差和朝向误差
```

- **单近邻回归：** 同时比较位置和姿态，取最近样本对应的完整六关节角，作为求解起点。
- **阻尼最小二乘修正：** 根据末端误差计算关节角调整量，并限制步长、进行回溯检查。
- **对照实验：** 比较固定起点下的伪逆法与阻尼法、直接近邻输出，以及500、2000、10000条样本辅助的阻尼法。

成功条件为位置误差小于 **0.1 mm**，且姿态误差小于 **0.001 rad**；最多接受150次更新。

## 数据

数据依据[Universal Robots公开的D–H参数](https://www.universal-robots.com/developer/hardware-and-motion/robot-motion-dh-parameters/)，在MATLAB中通过UR5e运动学模型计算生成。

每条记录包含六个关节角、三个位置坐标、九个旋转矩阵元素，以及最小奇异值和组别，共20列。回归输入为位置与姿态，输出为六个关节角。数据处理包括位置尺度归一化和关节角周期处理。

| 数据文件 | 记录数 | 用途 |
|---|---:|---|
| [sample_library.csv](arm_ik/sample_library.csv) | 10000 | 保存可供查询的样本 |
| [validation_targets.csv](arm_ik/validation_targets.csv) | 160 | 选择阻尼参数和姿态权重 |
| [test_targets.csv](arm_ik/test_targets.csv) | 600 | 固定参数后的独立评价 |

测试集包含300个普通目标和300个腕部近奇异目标。查询时只使用目标位姿，生成目标时的关节角不作为求解答案输入。

## 运行

实验使用MATLAB R2024b，算法通过基础MATLAB矩阵运算实现。

1. 下载仓库并解压。
2. 在MATLAB中打开`arm_ik/run_ik_study.m`。
3. 点击编辑器上方的**运行**。

默认运行会完成数据生成、参数选择、六组完整实验和结果保存，并自动生成、显示6张实验图。程序会自动切换至自身所在目录。

也可以在MATLAB当前文件夹切换到`arm_ik`后使用以下命令：

```matlab
run_ik_study;                 % 完整实验与绘图
run_ik_study('check');        % 基础数值检查
run_ik_study('figures');      % 根据已保存的实验数据重新绘图
run_ik_study('demo', 12);     % 展示第12个目标的详细求解过程
```

完整运行会更新当前目录中的实验数据和结果文件。单目标演示读取已保存的CSV与MAT文件。

## 实验结果

在同一批600个测试目标上，使用相同的精度要求进行比较。验证集选定阻尼参数`λ = 0.01`、姿态权重`β = 3`。

| 方法 | 成功目标数 | 成功率 |
|---|---:|---:|
| 固定起点＋伪逆法 | 452 / 600 | 75.33% |
| 固定起点＋阻尼最小二乘 | 503 / 600 | 83.83% |
| 直接近邻输出 | 0 / 600 | 0.00% |
| 500条样本＋阻尼修正 | 518 / 600 | 86.33% |
| 2000条样本＋阻尼修正 | 528 / 600 | 88.00% |
| 10000条样本＋阻尼修正 | 532 / 600 | 88.67% |

10000条样本辅助的方法比固定起点阻尼法净增加29个成功目标。在两者共同成功的470个目标上，更新次数中位数由 **21次降至6次**。直接近邻输出未达到共同精度要求，表明样本适合提供起点，仍需后续修正。

![相同成功目标上的更新次数与总耗时](arm_ik/figures/paired_efficiency.png)

增加样本可以改善初始匹配，但也增加查找时间。本次实验中，10000条样本的总体成功率更高，2000条样本的总耗时中位数更低。运行耗时会随本机环境和运行状态变化。

![样本数量与初始误差、计算时间](arm_ik/figures/library_tradeoff.png)

总体改善并不表示每个目标都改善。目标12的更新次数由139次降至3次；目标310由失败变为成功，而目标323出现相反变化。评价需要同时检查位置和朝向，并结合完整迭代过程。

![三个目标的误差变化](arm_ik/figures/case_convergence.png)

## 文件结构

```text
.
├── README.md
├── docs/
│   ├── 机械臂逆运动学研究.pdf
│   └── 机械臂逆运动学研究.docx
└── arm_ik/
    ├── run_ik_study.m
    ├── sample_library.csv
    ├── validation_targets.csv
    ├── test_targets.csv
    ├── experiment.mat
    ├── individual_results.csv
    └── figures/
```

- [论文PDF](docs/机械臂逆运动学研究.pdf) · [Word文档](docs/机械臂逆运动学研究.docx)
- [MATLAB源程序](arm_ik/run_ik_study.m)
- [逐目标结果](arm_ik/individual_results.csv)：记录六种配置对600个目标的成功标记、误差、更新次数、耗时与最终关节角，共3600条。
- [experiment.mat](arm_ik/experiment.mat)：保存模型参数、数据集、参数选择和实验结果。

### 全部结果图

| 图片 | 内容 |
|---|---|
| [coverage.png](arm_ik/figures/coverage.png) | 样本位置分布与目标生成构型特征 |
| [success_groups.png](arm_ik/figures/success_groups.png) | 普通组和腕部组的求解成功率 |
| [paired_efficiency.png](arm_ik/figures/paired_efficiency.png) | 共同成功目标上的更新次数与耗时 |
| [library_tradeoff.png](arm_ik/figures/library_tradeoff.png) | 样本数量对初始误差和计算成本的影响 |
| [case_convergence.png](arm_ik/figures/case_convergence.png) | 三个目标的位置与姿态误差变化 |
| [case_configurations.png](arm_ik/figures/case_configurations.png) | 目标12的初始与最终机械臂状态 |
