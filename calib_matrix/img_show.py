import cv2

img_file_path = '/home/xcmg/DATA_BAG/690_jr_fusion_sdk_test/988_jw_fusion_sdk.jpg'
img = cv2.imread(img_file_path)
cv2.imshow('image',img)
print(img.shape)
cv2.waitKey(0)
cv2.destroyWindow('image')



# import cv2

# def mouse_callback(event, x, y, flags, param):
#     """鼠标回调函数，实时更新坐标显示"""
#     if event == cv2.EVENT_MOUSEMOVE:
#         # 复制原始图像用于绘制（避免修改原始图像）
#         img_display = img.copy()
#         # 在图像上显示坐标
#         cv2.putText(img_display, f'({x}, {y})', (10, 30), 
#                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
#         # 显示更新后的图像
#         cv2.imshow('image', img_display)

# # 读取图像
# img_file_path = '/home/xcmg/DATA_BAG/690_jr_fusion_sdk_test/690_jr_fusion_sdk.jpg'
# img = cv2.imread(img_file_path)

# # 检查图像是否成功加载
# if img is None:
#     print("错误：无法加载图像，请检查文件路径")
#     exit()

# # 创建窗口并设置鼠标回调
# cv2.namedWindow('image')
# cv2.setMouseCallback('image', mouse_callback)

# # 初始显示图像
# cv2.imshow('image', img)
# print(f"图像尺寸: {img.shape} (高度, 宽度, 通道数)")

# # 等待按键关闭窗口
# cv2.waitKey(0)
# cv2.destroyAllWindows()