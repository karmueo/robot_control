# 每个有效载荷对应一次取戳结果，时间无效时不发布该图像。
uint8 SOURCE_UNKNOWN=0
uint8 SOURCE_EOF=1
uint8 SOURCE_SOE=2
# 有效时与 CompressedImage.header.stamp 相同，无效时为零。
builtin_interfaces/Time stamp
uint8 source
bool valid
string reason
