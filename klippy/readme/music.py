from ast import Num
from ctypes.wintypes import BYTE, UINT
from pickle import INT
import  reactor


# 时钟频率 (520MHz)
FREQ = 520000000

# 演奏速度 (每分钟节拍数)
BPM = 108

# 电机每转一圈的步数 (例如，1.8°电机 + 32细分 = 360/1.8 * 32 = 6400步)
STEPS_PER_REV = 10

# 加减速阶段的步数 (可以调整，步数越多，加减速越平滑)
ACCEL_STEPS = 10

# 电机分组 (每两个电机负责一个声部)
INSTRUMENTS = {
    'bass': [1, 3],         # 低音声部 (电机1, 电机3)
    'alto': [5, 7],         # 中音声部 (电机5, 电机7)
    'tenor': [9, 11],       # 次高音声部 (电机9, 电机11)
    'melody': [13, 15,1,3],     # 主旋律声部 (电机13, 电机15)
    'accomp': [9,11,5,7],       # 合成声部 (电机9, 电机11)

}

# 配套音符频率映射表（含A小调全音域，适配编曲节拍）
NOTE_FREQS = {
    # 超低音区（bass收尾用）
    'A1': 55.00, 'B1': 61.74, 'C2': 65.41, 'D2': 73.42, 'E2': 82.41, 'F2': 87.31, 'G2': 98.00,
    # 低音区（bass/tenor常用）
    'A2': 110.00, 'B2': 123.47, 'C3': 130.81, '#C3': 138.59, 'D3': 146.83, '#D3': 155.56, 'E3': 164.81, 'F3': 174.61, '#F3': 184.99, 'G3': 196.00, '#G3': 207.65, 'A3': 220.00, '#A3': 233.08, 'B3': 246.94,
    # 中低音区（tenor/alto常用）
    'C4': 261.63, '#C4': 277.18, 'D4': 293.66, '#D4': 311.13, 'E4': 329.63, 'F4': 349.23, '#F4': 369.99, 'G4': 392.00, '#G4': 415.30, 'A4': 440.00, '#A4': 466.16, 'B4': 493.88,
    # 中音区（alto/melody常用）
    'C5': 523.25, '#C5': 554.37, 'D5': 587.33, '#D5': 622.25, 'E5': 659.25, 'F5': 698.46, '#F5': 739.99, 'G5': 783.99, '#G5': 830.61, 'A5': 880.00, '#A5': 932.33, 'B5': 987.77, '#B5': 1046.50,
    # 高音区（melody常用）
    'C6': 1046.50, '#C6': 1108.73, 'D6': 1174.66, '#D6': 1244.51, 'E6': 1318.51, 'F6': 1396.91, '#F6': 1479.98, 'G6': 1567.98, '#G6': 1661.22, 'A6': 1760.00,
    # 休止符
    'REST': 0
}

# 计算每个音符对应的目标 interval 值 (匀速阶段的 interval)
NOTE_INTERVALS = {}
for note, freq in NOTE_FREQS.items():
    if freq > 0:
        # interval = 1 / (音符频率 * 每转步数 / 时钟频率)
        # 这个公式将音符频率转换为 Klipper 所需的时钟周期间隔
        NOTE_INTERVALS[note] = int(FREQ / (freq * STEPS_PER_REV))
    else:
        NOTE_INTERVALS[note] = 0 # 休止符

# 计算四分音符的时长（秒）
QUARTER_NOTE_DURATION = 60.0 / BPM

#=======================================乐谱=========================================
MUSIC_SCORE_IRON_FLOOD1 = [
    # === 第 1 小节 (C 和弦) ===
    # 拍号: 4/4
    # 时值说明: 4 = 全音符, 2 = 二分音符, 1 = 四分音符, 0.5 = 八分音符, 0.25 = 十六分音符
    ('C5', 1, 'melody'), ('E4', 1, 'alto'), ('C3', 1, 'tenor'), ('C2', 1, 'bass'),
    ('E5', 1, 'melody'), ('G4', 1, 'alto'), ('E3', 1, 'tenor'), ('G2', 1, 'bass'),
    ('G5', 1, 'melody'), ('C5', 1, 'alto'), ('G3', 1, 'tenor'), ('C3', 1, 'bass'),
    ('C6', 1, 'melody'), ('E4', 1, 'alto'), ('C3', 1, 'tenor'), ('REST', 1, 'bass'),

    # === 第 2 小节 (G 和弦) ===
    ('B5', 1, 'melody'), ('B4', 1, 'alto'), ('B2', 1, 'tenor'), ('G2', 1, 'bass'),
    ('A5', 1, 'melody'), ('D5', 1, 'alto'), ('D3', 1, 'tenor'), ('B2', 1, 'bass'),
    ('G5', 1, 'melody'), ('G4', 1, 'alto'), ('G3', 1, 'tenor'), ('D3', 1, 'bass'),
    ('E5', 1, 'melody'), ('B4', 1, 'alto'), ('B2', 1, 'tenor'), ('G2', 1, 'bass'),

    # === 第 3 小节 (Am 和弦) ===
    ('A5', 1, 'melody'), ('A4', 1, 'alto'), ('A2', 1, 'tenor'), ('A2', 1, 'bass'),
    ('C6', 1, 'melody'), ('C5', 1, 'alto'), ('C3', 1, 'tenor'), ('E3', 1, 'bass'),
    ('E6', 1, 'melody'), ('E4', 1, 'alto'), ('E3', 1, 'tenor'), ('A2', 1, 'bass'),
    ('C6', 1, 'melody'), ('A4', 1, 'alto'), ('C3', 1, 'tenor'), ('REST', 1, 'bass'),

    # === 第 4 小节 (F 和弦) ===
    ('F5', 1, 'melody'), ('F4', 1, 'alto'), ('F2', 1, 'tenor'), ('F2', 1, 'bass'),
    ('A5', 1, 'melody'), ('A4', 1, 'alto'), ('A2', 1, 'tenor'), ('A2', 1, 'bass'),
    ('C6', 1, 'melody'), ('C5', 1, 'alto'), ('C3', 1, 'tenor'), ('C3', 1, 'bass'),
    ('D6', 1, 'melody'), ('F4', 1, 'alto'), ('F2', 1, 'tenor'), ('F2', 1, 'bass'),

    # === 第 5 小节 (C 和弦) ===
    ('C5', 0.5, 'melody'), ('E4', 0.5, 'alto'), ('C3', 0.5, 'tenor'), ('C2', 0.5, 'bass'),
    ('D5', 0.5, 'melody'), ('G4', 0.5, 'alto'), ('D3', 0.5, 'tenor'), ('D2', 0.5, 'bass'),
    ('E5', 0.5, 'melody'), ('C5', 0.5, 'alto'), ('E3', 0.5, 'tenor'), ('G2', 0.5, 'bass'),
    ('F5', 0.5, 'melody'), ('E4', 0.5, 'alto'), ('G3', 0.5, 'tenor'), ('C3', 0.5, 'bass'),
    ('G5', 0.5, 'melody'), ('REST', 0.5, 'alto'), ('C3', 0.5, 'tenor'), ('REST', 0.5, 'bass'),
    ('A5', 0.5, 'melody'), ('REST', 0.5, 'alto'), ('REST', 0.5, 'tenor'), ('REST', 0.5, 'bass'),
    ('B5', 0.5, 'melody'), ('REST', 0.5, 'alto'), ('REST', 0.5, 'tenor'), ('REST', 0.5, 'bass'),
    ('C6', 0.5, 'melody'), ('REST', 0.5, 'alto'), ('REST', 0.5, 'tenor'), ('REST', 0.5, 'bass'),

    # === 第 6 小节 (G 和弦) ===
    ('B5', 2, 'melody'), ('B4', 2, 'alto'), ('B2', 2, 'tenor'), ('G2', 2, 'bass'),
    ('A5', 1, 'melody'), ('D5', 1, 'alto'), ('D3', 1, 'tenor'), ('B2', 1, 'bass'),
    ('G5', 1, 'melody'), ('G4', 1, 'alto'), ('G3', 1, 'tenor'), ('D3', 1, 'bass'),

    # === 第 7 小节 (Em 和弦) ===
    ('E5', 1, 'melody'), ('E4', 1, 'alto'), ('E2', 1, 'tenor'), ('E2', 1, 'bass'),
    ('G5', 1, 'melody'), ('G4', 1, 'alto'), ('G2', 1, 'tenor'), ('G2', 1, 'bass'),
    ('B5', 1, 'melody'), ('B4', 1, 'alto'), ('B2', 1, 'tenor'), ('B2', 1, 'bass'),
    ('G5', 1, 'melody'), ('G4', 1, 'alto'), ('G2', 1, 'tenor'), ('E2', 1, 'bass'),

    # === 第 8 小节 (C 和弦 - 结束) ===
    ('C5', 4, 'melody'), ('C4', 4, 'alto'), ('C3', 4, 'tenor'), ('C2', 4, 'bass'),
]

MUSIC_SCORE12345678 = [
    # ====== 第一声部 (melody) 演奏 ======
    # 1 (do)
    ('C5', 2, 'melody'), ('REST', 2, 'alto'), ('REST', 2, 'tenor'), ('REST', 2, 'bass'),
    # ====== 第二声部 (alto) 演奏 ======
    # 1 (do)
    ('REST', 2, 'melody'), ('C4', 2, 'alto'), ('REST', 2, 'tenor'), ('REST', 2, 'bass'),
    # ====== 第三声部 (tenor) 演奏 ======
    # 1 (do)
    ('REST', 2, 'melody'), ('REST', 2, 'alto'), ('C3', 2, 'tenor'), ('REST', 2, 'bass'),
    # ====== 第四声部 (bass) 演奏 ======
    # 1 (do)
    ('REST', 2, 'melody'), ('REST', 2, 'alto'), ('REST', 2, 'tenor'), ('C2', 2, 'bass'),
]

MUSIC_SCORE_IRON_FLOOD = [
    # 第(1)部分 - 旋律声部（melody）
    ('REST', 0.5, 'melody'), ('REST', 0.5, 'melody'), ('REST', 0.5, 'melody'), ('REST', 0.5, 'melody'),
    ('A5', 1, 'melody'), ('C5', 1, 'melody'), ('REST', 1, 'melody'), ('REST', 1, 'melody'),
    ('E5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('A5', 0.5, 'melody'), ('A5', 0.5, 'melody'),
    ('B5', 0.5, 'melody'), ('B5', 0.5, 'melody'), ('C6', 0.5, 'melody'), ('C6', 0.5, 'melody'),
    ('D6', 0.5, 'melody'), ('D6', 0.5, 'melody'), ('C6', 0.5, 'melody'), ('C6', 0.5, 'melody'),
    ('B5', 0.5, 'melody'), ('B5', 0.5, 'melody'), ('C6', 0.5, 'melody'), ('C6', 0.5, 'melody'),
    ('A5', 1, 'melody'), ('C5', 1, 'melody'), ('REST', 1, 'melody'), ('REST', 1, 'melody'),

    # 第(1)部分 - 伴奏声部（accomp）
    ('A3', 1, 'accomp'), ('A3', 1, 'accomp'), ('REST', 1, 'accomp'), ('REST', 1, 'accomp'),
    ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'),
    ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'),
    ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'),
    ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'),
    ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'),

    # 第(5)部分 - 旋律声部（melody）
    ('E5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('A5', 0.5, 'melody'), ('A5', 0.5, 'melody'),
    ('B5', 0.5, 'melody'), ('B5', 0.5, 'melody'), ('C6', 0.5, 'melody'), ('C6', 0.5, 'melody'),
    ('D6', 0.5, 'melody'), ('D6', 0.5, 'melody'), ('C6', 0.5, 'melody'), ('C6', 0.5, 'melody'),
    ('E5', 0.5, 'melody'), ('E5', 0.5, 'melody'),
    ('A5', 0.5, 'melody'), ('D5', 0.5, 'melody'), ('C5', 0.5, 'melody'), ('A5', 0.5, 'melody'),
    ('D5', 0.5, 'melody'), ('D5', 0.5, 'melody'), ('C5', 0.5, 'melody'), ('A5', 0.5, 'melody'),
    ('B5', 0.5, 'melody'), ('G5', 0.5, 'melody'), ('D6', 0.5, 'melody'), ('B5', 0.5, 'melody'),
    ('G5', 0.5, 'melody'), ('G5', 0.5, 'melody'), ('D6', 0.5, 'melody'), ('B5', 0.5, 'melody'),
    ('A5', 1, 'melody'), ('C5', 0.5, 'melody'), ('C5', 0.5, 'melody'), ('C5', 0.5, 'melody'),
    ('REST', 0.5, 'melody'), ('A5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('A5', 0.5, 'melody'),
    ('B5', 0.5, 'melody'),
    ('C5', 1, 'melody'), ('D5', 0.5, 'melody'), ('D5', 0.5, 'melody'), ('D5', 0.5, 'melody'),
    ('REST', 0.5, 'melody'), ('C5', 0.5, 'melody'), ('D5', 0.5, 'melody'), ('A5', 0.5, 'melody'),
    ('B5', 0.5, 'melody'),

    # 第(5)部分 - 伴奏声部（accomp）
    ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'),
    ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'),
    ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'),
    ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'),
    ('D3', 0.5, 'accomp'), ('C3', 0.5, 'accomp'), ('D3', 0.5, 'accomp'), ('C3', 0.5, 'accomp'),
    ('G3', 0.5, 'accomp'), ('D3', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('D3', 0.5, 'accomp'),
    ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'),
    ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'),
    ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'),
    ('D3', 0.5, 'accomp'), ('C3', 0.5, 'accomp'), ('D3', 0.5, 'accomp'), ('C3', 0.5, 'accomp'),
    ('D3', 0.5, 'accomp'), ('C3', 0.5, 'accomp'), ('D3', 0.5, 'accomp'), ('C3', 0.5, 'accomp'),

    # 第(9)部分 - 旋律声部（melody）
    ('G5', 0.5, 'melody'), ('C5', 0.5, 'melody'), ('REST', 0.5, 'melody'), ('D5', 0.5, 'melody'),
    ('D6', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('C5', 0.5, 'melody'),
    ('D6', 0.5, 'melody'), ('B5', 0.5, 'melody'), ('REST', 0.5, 'melody'), ('G5', 0.5, 'melody'),
    ('G5', 0.5, 'melody'), ('D6', 0.5, 'melody'), ('B5', 0.5, 'melody'), ('G5', 0.5, 'melody'),
    ('G5', 0.5, 'melody'), ('D6', 0.5, 'melody'), ('B5', 0.5, 'melody'),
    ('A5', 1, 'melody'), ('C5', 0.5, 'melody'), ('C5', 0.5, 'melody'), ('C5', 0.5, 'melody'),
    ('REST', 0.5, 'melody'), ('A5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('A5', 0.5, 'melody'),
    ('B5', 0.5, 'melody'),
    ('C5', 1, 'melody'), ('D5', 0.5, 'melody'), ('D5', 0.5, 'melody'), ('D5', 0.5, 'melody'),
    ('REST', 0.5, 'melody'), ('C5', 0.5, 'melody'), ('D5', 0.5, 'melody'), ('A5', 0.5, 'melody'),
    ('B5', 0.5, 'melody'),

    # 第(9)部分 - 伴奏声部（accomp）
    ('C3', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('C3', 0.5, 'accomp'), ('G3', 0.5, 'accomp'),
    ('C3', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('C3', 0.5, 'accomp'), ('G3', 0.5, 'accomp'),
    ('G3', 0.5, 'accomp'), ('D3', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('D3', 0.5, 'accomp'),
    ('G3', 0.5, 'accomp'), ('D3', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('D3', 0.5, 'accomp'),
    ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'),
    ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'),
    ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'),
    ('D3', 0.5, 'accomp'), ('C3', 0.5, 'accomp'), ('D3', 0.5, 'accomp'), ('C3', 0.5, 'accomp'),
    ('D3', 0.5, 'accomp'), ('C3', 0.5, 'accomp'), ('D3', 0.5, 'accomp'), ('C3', 0.5, 'accomp'),

    # 第(13)部分 - 旋律声部（melody）
    ('E5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('A5', 0.5, 'melody'), ('A5', 0.5, 'melody'),
    ('B5', 0.5, 'melody'), ('B5', 0.5, 'melody'), ('C6', 0.5, 'melody'), ('C6', 0.5, 'melody'),
    ('D6', 0.5, 'melody'), ('D6', 0.5, 'melody'), ('E6', 0.5, 'melody'), ('E6', 0.5, 'melody'),
    ('F6', 0.5, 'melody'), ('F6', 0.5, 'melody'), ('E6', 0.5, 'melody'), ('E6', 0.5, 'melody'),
    ('D6', 0.5, 'melody'), ('D6', 0.5, 'melody'), ('C6', 0.5, 'melody'), ('C6', 0.5, 'melody'),
    ('B5', 0.5, 'melody'), ('B5', 0.5, 'melody'), ('A5', 0.5, 'melody'), ('A5', 0.5, 'melody'),
    ('A5', 2, 'melody'), ('REST', 2, 'melody'), ('REST', 2, 'melody'), ('REST', 2, 'melody'),

    # 第(13)部分 - 伴奏声部（accomp）
    ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'),
    ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('A3', 0.5, 'accomp'), ('E3', 0.5, 'accomp'),
    ('B3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'), ('B3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'),
    ('C4', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'), ('G3', 0.5, 'accomp'),
    ('C4', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'), ('G3', 0.5, 'accomp'),
    ('B3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'), ('B3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'),
    ('A3', 2, 'accomp'), ('E3', 2, 'accomp'), ('A3', 2, 'accomp'), ('E3', 2, 'accomp'),
    
    # 第(17)部分 - 旋律声部（melody）
    ('E5', 0.5, 'melody'), ('REST', 0.5, 'melody'),
    ('REST', 0.5, 'melody'), ('G5', 0.5, 'melody'), ('B5', 0.5, 'melody'), ('C6', 0.5, 'melody'),
    ('D5', 0.5, 'melody'), ('REST', 0.5, 'melody'),
    ('C6', 0.5, 'melody'), ('B5', 0.5, 'melody'),
    ('A5', 0.5, 'melody'), ('G5', 0.5, 'melody'),
    ('E5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('REST', 0.5, 'melody'),
    ('C6', 0.5, 'melody'), ('A5', 0.5, 'melody'), ('C6', 0.5, 'melody'), ('E5', 0.5, 'melody'),
    ('F5', 0.5, 'melody'), ('F5', 0.5, 'melody'), ('F5', 0.5, 'melody'), ('REST', 0.5, 'melody'),
    ('G5', 0.5, 'melody'), ('F5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('D5', 0.5, 'melody'),

    # 第(17)部分 - 伴奏声部（accomp）
    ('C3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'), ('C3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'),
    ('G3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'),
    ('G3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'),
    ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'),
    ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'),
    ('C3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'), ('C3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'),
    ('G3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'),

    # 第(21)部分 - 旋律声部（melody）
    ('E5', 0.5, 'melody'), ('C6', 0.5, 'melody'),
    ('REST', 0.5, 'melody'), ('G5', 0.5, 'melody'), ('G5', 0.5, 'melody'), ('C6', 0.5, 'melody'),
    ('D5', 0.5, 'melody'),
    ('REST', 0.5, 'melody'), ('D5', 0.5, 'melody'), ('D5', 0.5, 'melody'), ('B5', 0.5, 'melody'), ('B5', 0.5, 'melody'),
    ('A5', 0.5, 'melody'), ('C6', 0.5, 'melody'), ('F5', 0.5, 'melody'), ('C6', 0.5, 'melody'),
    ('E5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('B5', 0.5, 'melody'), ('B5', 0.5, 'melody'),

    # 第(21)部分 - 伴奏声部（accomp）
    ('C3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'), ('C3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'),
    ('G3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'),
    ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'),
    ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'),
    ('C3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'), ('C3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'),
    ('G3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'),

    # 第(25)部分 - 旋律声部（melody）
    ('A5', 0.5, 'melody'), ('C6', 0.5, 'melody'), ('F5', 0.5, 'melody'), ('G5', 0.5, 'melody'), ('F5', 0.5, 'melody'), ('D5', 0.5, 'melody'),
    ('E5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('B5', 0.5, 'melody'), ('B5', 0.5, 'melody'),
    ('REST', 0.5, 'melody'), ('A5', 0.5, 'melody'), ('C6', 0.5, 'melody'), ('F5', 0.5, 'melody'), ('C6', 0.5, 'melody'),
    ('E5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('REST', 0.5, 'melody'), ('B5', 0.5, 'melody'), ('A5', 0.5, 'melody'), ('REST', 0.5, 'melody'), ('G5', 0.5, 'melody'), ('A5', 0.5, 'melody'), ('G5', 0.5, 'melody'), ('F5', 0.5, 'melody'),

    # 第(25)部分 - 伴奏声部（accomp）
    ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'),
    ('C3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'), ('C3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'),
    ('G3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'),
    ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'),
    ('C3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'), ('C3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'),
    ('G3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'),

    # 第(29)部分 - 旋律声部（melody）
    ('A5', 0.5, 'melody'), ('B5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('A5', 0.5, 'melody'), ('B5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('REST', 1, 'melody'),
    ('G5', 0.5, 'melody'), ('A5', 0.5, 'melody'), ('D5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('#G5', 0.5, 'melody'), ('B5', 0.5, 'melody'), ('G5', 0.5, 'melody'), ('B5', 0.5, 'melody'),
    ('REST', 0.5, 'melody'), ('A5', 0.5, 'melody'), ('C6', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('F5', 0.5, 'melody'), ('C6', 0.5, 'melody'), ('B5', 0.5, 'melody'), ('E5', 0.5, 'melody'),
    ('E5', 0.5, 'melody'), ('G5', 0.5, 'melody'), ('F5', 0.5, 'melody'), ('D5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('D5', 0.5, 'melody'),

    # 第(29)部分 - 伴奏声部（accomp）
    ('C3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'), ('C3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'), ('REST', 1, 'accomp'),
    ('D3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'), ('D3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('B4', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('B4', 0.5, 'accomp'),
    ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'),
    ('C3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'), ('C3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'),

    # 第(33)部分 - 旋律声部（melody）
    ('REST', 0.5, 'melody'), ('A5', 0.5, 'melody'), ('C6', 0.5, 'melody'), ('F5', 0.5, 'melody'), ('B5', 0.5, 'melody'), ('E5', 0.5, 'melody'),
    ('E5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('D5', 0.5, 'melody'), ('D5', 0.5, 'melody'), ('B5', 0.5, 'melody'), ('E5', 0.5, 'melody'),
    ('REST', 0.5, 'melody'), ('G5', 0.5, 'melody'), ('A5', 0.5, 'melody'), ('F5', 0.5, 'melody'), ('A5', 0.5, 'melody'), ('E5', 0.5, 'melody'),
    ('E5', 0.5, 'melody'), ('A5', 0.5, 'melody'), ('F5', 0.5, 'melody'), ('D5', 0.5, 'melody'), ('B5', 0.5, 'melody'), ('G5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('B5', 0.5, 'melody'),

    # 第(33)部分 - 伴奏声部（accomp）
    ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'),
    ('C3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'), ('C3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'), ('C3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'),
    ('G3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'),
    ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'), ('E3', 0.5, 'accomp'), ('G4', 0.5, 'accomp'),
    ('C3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'), ('C3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'), ('G3', 0.5, 'accomp'), ('D4', 0.5, 'accomp'),
  
  # 第(37)部分 - 旋律声部（melody）
    ('F4', 0.5, 'melody'), ('D4', 0.5, 'melody'),
    ('REST', 0.5, 'melody'), ('D5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('F5', 0.5, 'melody'),
    ('REST', 1, 'melody'),
    ('G5', 0.75, 'melody'), ('A5', 0.75, 'melody'), ('B5', 0.75, 'melody'), ('B5', 0.5, 'melody'),
    ('D6', 0.75, 'melody'), ('A5', 0.75, 'melody'), ('F5', 0.75, 'melody'),
    ('#C5', 0.5, 'melody'), ('E5', 0.5, 'melody'),
    ('#C5', 0.5, 'melody'), ('C5', 0.5, 'melody'),
    ('REST', 0.5, 'melody'), ('C5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('F5', 0.5, 'melody'),
    ('E5', 0.5, 'melody'), ('REST', 1, 'melody'),
    ('E5', 0.5, 'melody'), ('D5', 0.5, 'melody'), ('A5', 0.5, 'melody'),

    # 第(37)部分 - 伴奏声部（accomp）
    ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'), ('C4', 0.5, 'accomp'),
    ('D3', 0.5, 'accomp'), ('D3', 0.5, 'accomp'), ('A4', 0.5, 'accomp'), ('A4', 0.5, 'accomp'), ('F4', 0.5, 'accomp'), ('F4', 0.5, 'accomp'),
    ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'),
    ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'),

    # 第(41)部分 - 旋律声部（melody）
    ('#A5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('D5', 0.5, 'melody'), ('A5', 0.5, 'melody'),
    ('REST', 1, 'melody'), ('F5', 0.5, 'melody'),
    ('E5', 0.5, 'melody'), ('C5', 0.5, 'melody'), ('F5', 0.5, 'melody'),
    ('REST', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('E5', 0.5, 'melody'),
    ('F5', 0.5, 'melody'), ('C5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('C5', 0.5, 'melody'),
    ('REST', 0.5, 'melody'), ('C5', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('F5', 0.5, 'melody'),
    ('E5', 0.5, 'melody'), ('REST', 1, 'melody'),
    ('E5', 0.5, 'melody'), ('D5', 0.5, 'melody'), ('#F5', 0.5, 'melody'), ('E5', 0.5, 'melody'),

    # 第(41)部分 - 伴奏声部（accomp）
    ('E4', 0.5, 'accomp'), ('E4', 0.5, 'accomp'), ('E4', 0.5, 'accomp'), ('E4', 0.5, 'accomp'), ('B4', 0.5, 'accomp'), ('B4', 0.5, 'accomp'), ('B4', 0.5, 'accomp'), ('B4', 0.5, 'accomp'),
    ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'),
    ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'),
    ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'),

    # 第(45)部分 - 旋律声部（melody）
    ('#F5', 0.5, 'melody'), ('E5', 0.5, 'melody'),
    ('REST', 1, 'melody'), ('F5', 0.5, 'melody'), ('G5', 0.5, 'melody'),
    ('C6', 0.5, 'melody'), ('D6', 0.5, 'melody'), ('#A5', 0.5, 'melody'), ('#F5', 0.5, 'melody'),
    ('REST', 1, 'melody'), ('C6', 0.5, 'melody'), ('F5', 0.5, 'melody'),
    ('C6', 0.5, 'melody'), ('C6', 0.5, 'melody'),
    ('REST', 0.5, 'melody'), ('E5', 0.5, 'melody'), ('D5', 0.5, 'melody'), ('F5', 0.5, 'melody'),
    ('E6', 0.5, 'melody'), ('D6', 0.5, 'melody'), ('A5', 0.5, 'melody'),
    ('REST', 2, 'melody'), ('REST', 2, 'melody'), ('REST', 2, 'melody'),

    # 第(45)部分 - 伴奏声部（accomp）
    ('E4', 0.5, 'accomp'), ('E4', 0.5, 'accomp'), ('E4', 0.5, 'accomp'), ('E4', 0.5, 'accomp'), ('B4', 0.5, 'accomp'), ('B4', 0.5, 'accomp'), ('B4', 0.5, 'accomp'), ('B4', 0.5, 'accomp'),
    ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'),
    ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'),
    ('D4', 0.5, 'accomp'), ('D4', 0.5, 'accomp'), ('D4', 0.5, 'accomp'), ('D4', 0.5, 'accomp'), ('A4', 0.5, 'accomp'), ('A4', 0.5, 'accomp'), ('A4', 0.5, 'accomp'), ('A4', 0.5, 'accomp'),
    ('REST', 2, 'accomp'), ('REST', 2, 'accomp'), ('REST', 2, 'accomp'),

    # 第(49)部分 - 旋律声部（melody）
    ('D5', 0.5, 'melody'), ('A5', 0.5, 'melody'),
    ('REST', 1, 'melody'), ('F5', 0.5, 'melody'),
    ('REST', 1, 'melody'), ('F5', 0.5, 'melody'), ('E5', 0.5, 'melody'),
    ('REST', 1, 'melody'), ('#B5', 0.5, 'melody'), ('F5', 0.5, 'melody'),
    ('REST', 1, 'melody'),
    ('REST', 0.5, 'melody'), ('REST', 0.5, 'melody'), ('REST', 0.5, 'melody'), ('REST', 0.5, 'melody'),
    ('F5', 0.75, 'melody'), ('F5', 0.75, 'melody'), ('E5', 0.75, 'melody'), ('E5', 0.75, 'melody'), ('C5', 0.75, 'melody'), ('C5', 0.75, 'melody'),
    ('REST', 1, 'melody'), ('REST', 1, 'melody'),

    # 第(49)部分 - 伴奏声部（accomp）
    ('D4', 0.5, 'accomp'), ('D4', 0.5, 'accomp'), ('D4', 0.5, 'accomp'), ('D4', 0.5, 'accomp'), ('A4', 0.5, 'accomp'), ('A4', 0.5, 'accomp'), ('A4', 0.5, 'accomp'), ('A4', 0.5, 'accomp'),
    ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'), ('F3', 0.5, 'accomp'),
    ('E4', 0.5, 'accomp'), ('E4', 0.5, 'accomp'), ('E4', 0.5, 'accomp'), ('E4', 0.5, 'accomp'),
    ('REST', 1, 'accomp'), ('REST', 1, 'accomp'), ('REST', 1, 'accomp'), ('REST', 1, 'accomp'),
    ('F5', 0.75, 'accomp'), ('F5', 0.75, 'accomp'), ('F5', 0.75, 'accomp'), ('F5', 0.75, 'accomp'),
    ('REST', 1, 'accomp'), ('REST', 1, 'accomp'),


]
# ==============================================================================
# 3. 核心功能区
# ==============================================================================

class MusicPlayer:
    def __init__(self,reactor):
        self.reactor = reactor
        self.send_callback = None
        # 用于跟踪每个电机的指令时间线，确保指令按顺序发送
        self.motor_timelines = {oid: [] for oid in [1, 3, 5, 7, 9, 11, 13, 15]}

    def register_send_callback(self, callback):
        """注册命令发送回调函数"""
        self.send_callback = callback
        print("发送回调函数已注册")

    def _send_command(self, cmd):
        """通过回调函数发送命令"""
        if self.send_callback:
            try:
                self.send_callback(cmd)
            except Exception as e:
                print(f"发送命令失败: {e}")
        else:
            print(f"未注册发送回调函数，命令未发送: {cmd}")

    def _calculate_motion_profile(self, note, duration):
        """
        为一个音符计算运动 profile (加速-匀速-减速)
        返回一个包含 (interval, count, add) 元组的列表
        """
        if note == 'REST':
            # 休止符，生成一个长时间间隔的空指令来占位
            rest_duration_sec = duration * QUARTER_NOTE_DURATION
            # 估算一个足够长的 interval 来度过休止时间
            rest_interval = int(FREQ * rest_duration_sec)
            return [(rest_interval, 1, 0)]

        target_interval = NOTE_INTERVALS[note]
        note_duration_sec = duration * QUARTER_NOTE_DURATION

        # 计算音符应持续的总步数
        total_steps = int(note_duration_sec * (FREQ / target_interval))

        profile = []

        # 如果总步数太少，不进行加减速，直接匀速
        if total_steps < 2 * ACCEL_STEPS:
            profile.append((target_interval, total_steps, 0))
            return profile

        # 1. 加速阶段
        # 从一个较慢的速度开始 (例如，目标速度的1/4)
        start_interval = target_interval * 4
        # 计算加速阶段每步的 interval 增量 (为负值，使 interval 减小)
        # 最终达到 target_interval
        accel_add = (target_interval - start_interval) // ACCEL_STEPS
        profile.append((start_interval, ACCEL_STEPS, accel_add))

        # 2. 匀速阶段
        cruise_steps = total_steps - 2 * ACCEL_STEPS
        profile.append((target_interval, cruise_steps, 0))

        # 3. 减速阶段
        # 从 target_interval 减速到停止 (interval 增大)
        decel_add = -accel_add # 减速的增量与加速时相反
        profile.append((target_interval, ACCEL_STEPS, decel_add))

        return profile

    def play_music(self):
        """生成并发送完整的音乐指令序列（优化版）"""
        if not self.send_callback:
            print("错误：请先注册发送回调函数！")
            return


        # --- 步骤 1 : 生成所有指令 ---

        # 格式为 (oid byte,开始运行的时钟数 64位无符号, 指令 str)
        all_commands = [bytes,int,str]

        # 初始化
        for idx, oid in enumerate(enable_oids):
            all_commands.append([oid,{int(FREQ / 100 * (idx+1))},f"queue_digital_out oid={oid} clock={int(FREQ / 100 * (idx+1))} on_ticks=0"])

        # 所有电机初始化为当前时钟
        for oid in self.motor_timelines.keys():
            all_commands.append([oid,0,f"reset_step_clock oid={oid} clock=0"])
        
        # 每个电机当前已发送指令的脉冲计数器
        motor_pulse_counter = {oid: 0 for oid in self.motor_timelines.keys()}

        for i, (note, duration, part) in enumerate(MUSIC_SCORE_IRON_FLOOD):
            print(f"[{i+1}/{len(MUSIC_SCORE_IRON_FLOOD)}] 处理音符: {note} ({duration}拍) - 声部: {part}")

            # 获取该音符在全局时间线上的理论开始时间（秒），用于宏观排序
            note_global_start_time_sec = self._get_note_start_time(i)
        
            for oid in INSTRUMENTS[part]:
                motion_profile = self._calculate_motion_profile(note, duration)
            
                # 计算这个motion_profile对应的总脉冲数，用于更新计数器
                total_pulses_for_note = sum(count for _, count, _ in motion_profile if count > 0)

                # 计算这个音符的精确开始时间（秒）
                # 基于该电机已发送的脉冲数和其基础速度（假设匀速，这是一个合理的近似）
                # 注意：这里的velocity是一个假设的基础速度，你需要根据实际情况调整
                # 一个更精确的方法是在_calculate_motion_profile中返回每个阶段的时间点
               
                note_exact_start_time_sec =int(interval * count +add*count*count/2) 
            
                for (interval, count, add) in motion_profile:
                    if count <= 0:
                        continue
                    cmd = f"queue_step oid={oid} interval={interval} count={count} add={add}"
                    # 存储：(精确开始时间, 指令)
                    all_commands.append((note_exact_start_time_sec, cmd))

                # 更新该电机的脉冲计数器
                motor_pulse_counter[oid] += total_pulses_for_note

        

        # --- 准备工作 ---
        start_clock = int(self.reactor.monotonic() + FREQ / 100)
        enable_oids = [0, 2, 4, 6, 8, 10, 12, 14]
        time_offset = int(FREQ / 1000)
        print(f"速度: {BPM} BPM，四分音符时长: {QUARTER_NOTE_DURATION:.2f}秒")

        # --- 步骤 2 : 按精确的开始时间排序所有指令 ---
        all_commands.sort(key=lambda x: x[0])
        print(f"\n所有指令已生成并按精确时间排序，共 {len(all_commands)} 条指令。")


    



      

        # --- 步骤 3 (优化): 采用1秒窗口策略发送指令 ---
        import time
        start_send_real_time = time.time()
        command_index = 0
        total_commands = len(all_commands)
    
        start_time = start_clock + FREQ
        quene_time = 0
        print("\n开始按1秒窗口发送指令...")
        while command_index < total_commands:
         
            window_end_time = start_time + int(FREQ)
        
            print(f"\n--- 发送窗口 [{start_time:.2f}s, {window_end_time:.2f}s) ---")
        
            
            commands_sent_in_this_window = 0
            while command_index < total_commands:
                cmd_start_time, cmd = all_commands[command_index]
            
                if cmd_start_time < window_end_time:
                    self._send_command(cmd)
                    command_index += 1
                    commands_sent_in_this_window += 1
                else:
                    # 因为列表已排序，后面的指令时间更大，所以可以退出内层循环
                    break
        
            print(f"在本次窗口中发送了 {commands_sent_in_this_window} 条指令。")

            # 如果还有指令未发送，则等待一小段时间后再检查下一个窗口
            if command_index < total_commands:
                # 计算需要等待的时间，确保下一次检查时，窗口能平滑衔接
                # 这里等待0.5秒是一个经验值，可以调整
                sleep_time = 0.2
                print(f"等待 {sleep_time}s 后检查下一个窗口...")
                time.sleep(sleep_time)
    
        # --- 步骤 4: 发送结束指令 ---
        # 计算总时长并关闭所有电机
        # 总时长可以从最后一条指令的开始时间和其持续时间估算
        if all_commands:
            last_cmd_start_time, _ = all_commands[-1]
            # 假设一个平均指令持续时间，或者从motion_profile中计算更精确的总时长
            estimated_total_duration = last_cmd_start_time + 1.0 
        else:
            estimated_total_duration = 0

        end_time = start_clock + int(estimated_total_duration * FREQ) + int(FREQ * 0.1)
        for oid in enable_oids:
            self._send_command(f"queue_digital_out oid={oid} clock={end_time} on_ticks=1")

        print(f"\n所有指令发送完成！预计总时长: {estimated_total_duration:.2f}秒")
        return estimated_total_duration

    def _get_note_start_time(self, note_index):
        """计算指定索引的音符在全局时间线上的起始时间（秒）"""
        start_time = 0.0
        for i in range(note_index):
            note, duration, _ = MUSIC_SCORE_IRON_FLOOD[i]
            start_time += duration * QUARTER_NOTE_DURATION
        return start_time

# ==============================================================================
# 4. 示例：外部发送函数实现
# ==============================================================================

def external_send_function(command):
    """外部命令发送函数示例"""
    # 在实际应用中，这里会将命令通过串口或其他方式发送给Klipper
    print(f"[发送] {command}")
    
    # 模拟网络延迟或串口发送延迟，这有助于在调试时观察指令流
    # import time
    # time.sleep(0.001)

# ==============================================================================
# 5. 执行区
# ==============================================================================
if __name__ == "__main__":
    import time
    
    try:
        print("=== 钢铁洪流进行曲演奏程序 (Klipper 固件适配版) ===")
        
        # 创建音乐播放器实例
        player = MusicPlayer()
        
        # 注册外部发送函数
        player.register_send_callback(external_send_function)
        
        # 等待用户确认
        input("\n按Enter键开始生成并发送指令...")
        
        # 设置起始时钟（可以从系统时间或其他源获取）
        start_clock = int(time.time() * 1000000)  # 使用微秒级时间作为起始时钟
        
        # 开始演奏
        total_duration = player.play_music(start_clock)
        
        print(f"\n指令全部发送完毕！预计总演奏时长: {total_duration:.2f}秒")
        
    except KeyboardInterrupt:
        print("\n程序被用户中断")
    except Exception as e:
        print(f"\n发生错误: {e}")
        import traceback
        traceback.print_exc()
    finally:
        print("程序结束")