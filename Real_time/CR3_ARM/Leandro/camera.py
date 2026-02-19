# este programa exibe a camera usb
import cv2

cap= cv2.VideoCapture(5)
while True:
    ret, frame= cap.read()
    cv2.imshow("Camera USB", frame)
    if cv2.waitKey(1) & 0xFF== ord('q'):
        break
cap.release()
cv2.destroyAllWindows()