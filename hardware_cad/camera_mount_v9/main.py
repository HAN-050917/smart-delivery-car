import sensor
import time
ROTATE_180 = True
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
if ROTATE_180:
	sensor.set_vflip(True)
	sensor.set_hmirror(True)
sensor.set_contrast(1)
sensor.set_gainceiling(16)
sensor.skip_frames(time=2000)
sensor.set_auto_whitebal(False)
sensor.set_auto_gain(False)
sensor.set_auto_exposure(False)
RED	   = (5, 100, 22, 127, 12, 127)
NEUTRAL   = (0, 255, -30, 30, -30, 30)
MIN_PIX   = 250
MAX_PIX   = 6000
AR_MIN	= 0.30
AR_MAX	= 1.30
FILL_MIN  = 0.12
FILL_MAX  = 0.85
LEFT_TH   = 0.55
MIN_HOLE_FRAC = 0.003
EDGE_REJECT = True
DEBUG	= True
VOTE_FRAMES = 30
VOTE_NEED   = 18
VOTE_MARGIN = 7
clock = time.clock()
def holes_info(img, x, y, w, h):
	n = 0
	hole_px = 0
	min_hole = max(8, int(w * h * MIN_HOLE_FRAC))
	for b in img.find_blobs([NEUTRAL], roi=(x, y, w, h),
							x_stride=1, y_stride=1,
							pixels_threshold=8, area_threshold=8,
							merge=False):
		if (b.x() <= x or b.y() <= y or
				b.x() + b.w() >= x + w or b.y() + b.h() >= y + h):
			continue
		if b.pixels() < min_hole:
			continue
		n += 1
		hole_px += b.pixels()
	return n, hole_px
def left_ink(img, x, y, w, h):
	rx0 = x + int(w * 0.05)
	rx1 = x + int(w * 0.28)
	ry0 = y + int(h * 0.30)
	ry1 = y + int(h * 0.70)
	rw = rx1 - rx0
	rh = ry1 - ry0
	if rw < 2 or rh < 2:
		return 0.0
	red_px = 0
	for b in img.find_blobs([RED], roi=(rx0, ry0, rw, rh),
							pixels_threshold=1, area_threshold=1,
							merge=False):
		red_px += b.pixels()
	return red_px / float(rw * rh)
def classify(img, x, y, w, h):
	holes, hole_px = holes_info(img, x, y, w, h)
	left = left_ink(img, x, y, w, h)
	if holes == 0:
		name = "C"
	elif left < LEFT_TH:
		name = "A"
	elif holes == 2:
		name = "B"
	elif holes == 1:
		name = "D"
	else:
		name = None
	return name, holes, left
votes = []
frame_i = 0
last_frame_name = None
while True:
	clock.tick()
	img = sensor.snapshot()
	frame_i += 1
	best_name = None
	best_pix = 0
	best_box = None
	best_feat = (0, 0.0)
	for b in img.find_blobs([RED],
							pixels_threshold=MIN_PIX,
							area_threshold=MIN_PIX,
							merge=True):
		w = b.w()
		h = b.h()
		if w < 8 or h < 8:
			continue
		if b.pixels() > MAX_PIX:
			continue
		if not (AR_MIN < w / h < AR_MAX):
			continue
		fill = b.pixels() / float(w * h)
		if not (FILL_MIN < fill < FILL_MAX):
			continue
		x = b.x()
		y = b.y()
		if EDGE_REJECT and (x == 0 or y == 0 or
							x + w >= img.width() or y + h >= img.height()):
			continue
		name, holes, left = classify(img, x, y, w, h)
		if name is None:
			continue
		if b.pixels() > best_pix:
			best_pix = b.pixels()
			best_name = name
			best_box = (x, y, w, h)
			best_feat = (holes, left)
	if best_name is not None:
		x, y, w, h = best_box
		img.draw_rectangle((x, y, w, h), thickness=2, color=(255, 0, 0))
		img.draw_string(x + 2, max(0, y - 14), best_name, color=(255, 255, 255), scale=2)
		if DEBUG and best_name != last_frame_name:
			print("  %s  洞=%d  左带=%.2f  %dx%d 像素=%d"
				  % (best_name, best_feat[0], best_feat[1], w, h, best_pix))
		last_frame_name = best_name
		votes.append(best_name)
		if len(votes) > VOTE_FRAMES:
			votes.pop(0)
	else:
		last_frame_name = None
	counts = {}
	for v in votes:
		counts[v] = counts.get(v, 0) + 1
	best = None
	best_n = 0
	for k in counts:
		if counts[k] > best_n:
			best_n = counts[k]
			best = k
	second = 0
	for k in counts:
		if k != best and counts[k] > second:
			second = counts[k]
	if best is not None and frame_i % 10 == 0:
		print("投票: %s %d/%d 领先%d" % (best, best_n, len(votes), best_n - second))
	if (len(votes) >= VOTE_FRAMES and best_n >= VOTE_NEED
			and best_n - second >= VOTE_MARGIN):
		print(">>> 最终结果: %s  (票数 %d/%d, 领先 %d)"
			  % (best, best_n, len(votes), best_n - second))
		break