class Config:
    # 运行模式
    DEBUG = False

    # 串口配置
    SERIAL_DEVICE = "/dev/serial/by-id/usb-Head_Controller_Head_Controller_CDC_02001D000951343132333738-if00"
    SERIAL_BAUDRATE = 115200

    # 舵机配置
    servo_count = 8
    test_servo_count = 8
    KP = [32] * 8
    KD = [32] * 8

    # UDP网络配置
    ip = ""
    port = 9003

    # 动画配置
    is_anim = False
    anim_file = "anim_data/neck.anim"
    anim_fps = 30
    demo_hz = 500

    # 实体动画运行参数
    LIVE_AMPLITUDE = 0.02
    LIVE_LIMIT_FRAMES = 300

    # RBF运动映射
    neck_config_file = "controller/neck_matrix_config.json"

    # 硬件配置文件
    servo_mapping_file = "controller/servo_mapping.json"
    servo_limits_file = "controller/servo_limits.json"
    live_profile_file = "controller/live_profile.json"

    # 原项目兼容参数
    pca9685_address = [0x40]
    pca_frequency = 50
