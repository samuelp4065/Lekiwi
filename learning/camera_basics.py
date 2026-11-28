import cv2
# print(cv2.__version__)
cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
print(cap.isOpened())
driver = cap.getBackendName()
print(driver)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
width = cap.get(cv2.CAP_PROP_FRAME_WIDTH)
height = cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
print(width, height)
for _ in range(30):
    ok, frame = cap.read()

# ok, frame = cap.read()

if not ok:
    print("Cannot read frame")

else:
    print(ok, frame.shape)
    saved = cv2.imwrite("test.jpg", frame)
    if saved:
        print("Frame saved successfully")
    else:
        print("Failed to save frame")

cap.release()
