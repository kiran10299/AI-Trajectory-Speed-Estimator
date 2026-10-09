import cv2
import numpy as np
import math
import time
import random
import sys

# ==========================================
# CONFIGURATION & CONSTANTS
# ==========================================
WINDOW_WIDTH = 1280
WINDOW_HEIGHT = 720
FPS_TARGET = 30

# Virtual Speed Trap Lines (Y coordinates)
LINE_A_Y = 280
LINE_B_Y = 460
CALIBRATED_DISTANCE_METERS = 18.0  # Real-world distance between Gate A and Gate B in meters

# Tracking Parameters
MAX_DISAPPEARED = 15
MAX_DISTANCE = 85

class TrackedObject:
    def __init__(self, object_id, centroid, bbox):
        self.id = object_id
        self.centroids = [centroid]
        self.bbox = bbox
        self.disappeared = 0
        self.time_line_a = None
        self.time_line_b = None
        self.speed_kmh = None
        self.direction = "Unknown"  # "Down" or "Up"
        self.color = (
            random.randint(60, 240),
            random.randint(120, 255),
            random.randint(180, 255)
        )

    def update(self, centroid, bbox):
        self.centroids.append(centroid)
        self.bbox = bbox
        self.disappeared = 0

        # Check Gate Crossing
        curr_y = centroid[1]
        prev_y = self.centroids[-2][1] if len(self.centroids) >= 2 else curr_y

        now = time.time()
        # Moving downwards (traffic heading down)
        if prev_y < LINE_A_Y <= curr_y:
            self.time_line_a = now
            self.direction = "Southbound"
        elif prev_y < LINE_B_Y <= curr_y and self.time_line_a is not None and self.speed_kmh is None:
            self.time_line_b = now
            dt = self.time_line_b - self.time_line_a
            if dt > 0.1:
                # speed in m/s -> km/h
                speed_mps = CALIBRATED_DISTANCE_METERS / dt
                self.speed_kmh = speed_mps * 3.6

        # Moving upwards (traffic heading up)
        elif prev_y > LINE_B_Y >= curr_y:
            self.time_line_b = now
            self.direction = "Northbound"
        elif prev_y > LINE_A_Y >= curr_y and self.time_line_b is not None and self.speed_kmh is None:
            self.time_line_a = now
            dt = self.time_line_a - self.time_line_b
            if dt > 0.1:
                speed_mps = CALIBRATED_DISTANCE_METERS / dt
                self.speed_kmh = speed_mps * 3.6

class MultiObjectTracker:
    def __init__(self):
        self.next_object_id = 1
        self.objects = {}

    def register(self, centroid, bbox):
        self.objects[self.next_object_id] = TrackedObject(self.next_object_id, centroid, bbox)
        self.next_object_id += 1

    def deregister(self, object_id):
        del self.objects[object_id]

    def update(self, detected_bboxes):
        if len(detected_bboxes) == 0:
            for obj_id in list(self.objects.keys()):
                self.objects[obj_id].disappeared += 1
                if self.objects[obj_id].disappeared > MAX_DISAPPEARED:
                    self.deregister(obj_id)
            return self.objects

        # Compute centroids of new detections
        input_centroids = np.zeros((len(detected_bboxes), 2), dtype="int")
        for i, (x, y, w, h) in enumerate(detected_bboxes):
            input_centroids[i] = (int(x + w / 2.0), int(y + h / 2.0))

        if len(self.objects) == 0:
            for i in range(len(detected_bboxes)):
                self.register(input_centroids[i], detected_bboxes[i])
        else:
            object_ids = list(self.objects.keys())
            object_centroids = [obj.centroids[-1] for obj in self.objects.values()]

            # Compute Euclidean distance matrix
            D = np.linalg.norm(np.array(object_centroids)[:, np.newaxis] - input_centroids, axis=2)

            rows = D.min(axis=1).argsort()
            cols = D.argmin(axis=1)[rows]

            used_rows = set()
            used_cols = set()

            for row, col in zip(rows, cols):
                if row in used_rows or col in used_cols:
                    continue
                if D[row, col] > MAX_DISTANCE:
                    continue

                obj_id = object_ids[row]
                self.objects[obj_id].update(input_centroids[col], detected_bboxes[col])
                used_rows.add(row)
                used_cols.add(col)

            unused_rows = set(range(0, D.shape[0])).difference(used_rows)
            unused_cols = set(range(0, D.shape[1])).difference(used_cols)

            for row in unused_rows:
                obj_id = object_ids[row]
                self.objects[obj_id].disappeared += 1
                if self.objects[obj_id].disappeared > MAX_DISAPPEARED:
                    self.deregister(obj_id)

            for col in unused_cols:
                self.register(input_centroids[col], detected_bboxes[col])

        return self.objects

class SyntheticHighwayGenerator:
    """Simulates multi-lane highway traffic for testing without physical video"""
    def __init__(self, w, h):
        self.w = w
        self.h = h
        self.lanes = [
            {'x': 260, 'dir': 1, 'speed_range': (4.0, 7.5)},
            {'x': 440, 'dir': 1, 'speed_range': (5.5, 9.0)},
            {'x': 700, 'dir': -1, 'speed_range': (4.5, 8.0)},
            {'x': 880, 'dir': -1, 'speed_range': (6.0, 9.5)}
        ]
        self.sim_vehicles = []
        self.spawn_timer = 0

    def step(self):
        self.spawn_timer += 1
        if self.spawn_timer % 32 == 0 and len(self.sim_vehicles) < 9:
            lane = random.choice(self.lanes)
            direction = lane['dir']
            sy = -70 if direction == 1 else self.h + 20
            speed = random.uniform(*lane['speed_range'])
            color = random.choice([(220, 80, 50), (45, 180, 230), (220, 220, 230), (50, 180, 80)])
            self.sim_vehicles.append({
                'x': lane['x'] + random.randint(-15, 15),
                'y': sy,
                'w': random.randint(52, 68),
                'h': random.randint(85, 110),
                'speed': speed * direction,
                'color': color
            })

        frame = np.full((self.h, self.w, 3), (35, 40, 50), dtype=np.uint8)

        # Draw Asphalt Highway
        cv2.rectangle(frame, (180, 0), (self.w - 180, self.h), (25, 28, 36), -1)
        # Lane Dividers
        for lx in [360, 540, 720, 900]:
            is_center = (lx == 540)
            col = (245, 200, 50) if is_center else (200, 200, 200)
            thick = 3 if is_center else 1
            for y_seg in range(0, self.h, 45):
                cv2.line(frame, (lx, y_seg), (lx, y_seg + 24), col, thick)

        # Update and render vehicles
        active_bboxes = []
        surviving = []
        for v in self.sim_vehicles:
            v['y'] += v['speed']
            # Draw vehicle body
            vx, vy, vw, vh = int(v['x']), int(v['y']), int(v['w']), int(v['h'])
            cv2.rectangle(frame, (vx, vy), (vx + vw, vy + vh), v['color'], -1)
            cv2.rectangle(frame, (vx, vy), (vx + vw, vy + vh), (255, 255, 255), 1)

            # Windshield
            ws_y = vy + int(vh * 0.22) if v['speed'] > 0 else vy + int(vh * 0.6)
            cv2.rectangle(frame, (vx + 5, ws_y), (vx + vw - 5, ws_y + 16), (20, 25, 30), -1)

            if -120 < vy < self.h + 120:
                surviving.append(v)
                active_bboxes.append((vx, vy, vw, vh))

        self.sim_vehicles = surviving
        return frame, active_bboxes

class SpeedEstimatorApp:
    def __init__(self):
        self.tracker = MultiObjectTracker()
        self.sim_mode = True
        self.sim_gen = SyntheticHighwayGenerator(WINDOW_WIDTH, WINDOW_HEIGHT)
        self.cap = None
        self.bg_subtractor = cv2.createBackgroundSubtractorMOG2(history=500, varThreshold=32, detectShadows=True)
        self.heatmap = np.zeros((WINDOW_HEIGHT, WINDOW_WIDTH), dtype=np.float32)
        self.show_heatmap = False
        self.recorded_speeds = []

    def switch_mode(self):
        self.sim_mode = not self.sim_mode
        if not self.sim_mode:
            self.cap = cv2.VideoCapture(0)
            print("Switched to Live Camera Mode.")
        else:
            if self.cap:
                self.cap.release()
                self.cap = None
            print("Switched to Synthetic Traffic Simulator Mode.")

    def run(self):
        print("AI Trajectory & Speed Estimator Running...")
        print("Controls: [SPACE] Toggle Demo Traffic / Camera | [H] Toggle Heatmap | [C] Clear | [Q] Quit")

        last_time = time.time()

        while True:
            if self.sim_mode:
                frame, detected_bboxes = self.sim_gen.step()
                time.sleep(1.0 / FPS_TARGET)
            else:
                ret, frame = self.cap.read()
                if not ret:
                    break
                frame = cv2.resize(frame, (WINDOW_WIDTH, WINDOW_HEIGHT))
                # Detect moving objects via background subtraction
                fg_mask = self.bg_subtractor.apply(frame)
                _, thresh = cv2.threshold(fg_mask, 200, 255, cv2.THRESH_BINARY)
                kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
                thresh = cv2.morphologyEx(thresh, cv2.MORPH_CLOSE, kernel)
                contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

                detected_bboxes = []
                for c in contours:
                    if cv2.contourArea(c) > 650:
                        x, y, w, h = cv2.boundingRect(c)
                        detected_bboxes.append((x, y, w, h))

            # Update Multi-Object Tracker
            tracked_objects = self.tracker.update(detected_bboxes)

            # Update Heatmap
            for obj in tracked_objects.values():
                cx, cy = obj.centroids[-1]
                if 0 <= cx < WINDOW_WIDTH and 0 <= cy < WINDOW_HEIGHT:
                    self.heatmap[cy, cx] += 1.0

            # -----------------------------------------------
            # VISUALIZATION & HUD RENDERING
            # -----------------------------------------------
            # Draw Virtual Speed Trap Gates
            cv2.line(frame, (0, LINE_A_Y), (WINDOW_WIDTH, LINE_A_Y), (34, 211, 238), 2)
            cv2.putText(frame, "SPEED TRAP GATE A", (40, LINE_A_Y - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (34, 211, 238), 2)

            cv2.line(frame, (0, LINE_B_Y), (WINDOW_WIDTH, LINE_B_Y), (244, 114, 182), 2)
            cv2.putText(frame, "SPEED TRAP GATE B", (40, LINE_B_Y + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (244, 114, 182), 2)

            # Render Tracking Boxes, IDs, and Velocities
            for obj_id, obj in tracked_objects.items():
                x, y, w, h = obj.bbox
                cx, cy = obj.centroids[-1]

                # Draw Bounding Box
                cv2.rectangle(frame, (x, y), (x + w, y + h), obj.color, 2)

                # Draw Trajectory Tail
                if len(obj.centroids) > 1:
                    for j in range(1, len(obj.centroids)):
                        pt1 = obj.centroids[j - 1]
                        pt2 = obj.centroids[j]
                        thickness = int(np.sqrt(16 / float(len(obj.centroids) - j + 1)) * 2)
                        cv2.line(frame, pt1, pt2, obj.color, max(1, thickness))

                # ID Label & Speed Badge
                badge_text = f"ID #{obj_id:02d}"
                if obj.speed_kmh is not None:
                    badge_text += f" | {obj.speed_kmh:.1f} km/h"
                    if obj.speed_kmh not in self.recorded_speeds:
                        self.recorded_speeds.append(obj.speed_kmh)

                cv2.rectangle(frame, (x, y - 26), (x + len(badge_text) * 11 + 10, y), (15, 23, 42), -1)
                cv2.rectangle(frame, (x, y - 26), (x + len(badge_text) * 11 + 10, y), obj.color, 1)
                cv2.putText(frame, badge_text, (x + 5, y - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 1)

            # Heatmap Overlay Toggle
            if self.show_heatmap:
                norm_heat = cv2.normalize(self.heatmap, None, 0, 255, cv2.NORM_MINMAX)
                heat_color = cv2.applyColorMap(norm_heat.astype(np.uint8), cv2.COLORMAP_JET)
                frame = cv2.addWeighted(frame, 0.65, heat_color, 0.35, 0)

            # -----------------------------------------------
            # TOP TELEMETRY HUD BAR
            # -----------------------------------------------
            cv2.rectangle(frame, (0, 0), (WINDOW_WIDTH, 56), (15, 23, 42), -1)
            cv2.line(frame, (0, 56), (WINDOW_WIDTH, 56), (56, 189, 248), 2)

            t_mode = "SYNTHETIC TRAFFIC SIM" if self.sim_mode else "LIVE WEBCAM STREAM"
            cv2.putText(frame, "AI TRAJECTORY & SPEED ESTIMATOR", (25, 28), cv2.FONT_HERSHEY_DUPLEX, 0.7, (255, 255, 255), 2)
            cv2.putText(frame, f"MODE: {t_mode}", (25, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (34, 211, 238), 1)

            # Stats
            avg_speed = np.mean(self.recorded_speeds) if self.recorded_speeds else 0.0
            stat_str = f"Active Targets: {len(tracked_objects)} | Tracked Total: {self.tracker.next_object_id - 1} | Avg Speed: {avg_speed:.1f} km/h"
            cv2.putText(frame, stat_str, (420, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (203, 213, 225), 1)

            # Controls
            ctrl_str = "[SPACE] Switch Source  [H] Heatmap  [C] Clear  [Q] Quit"
            cv2.putText(frame, ctrl_str, (WINDOW_WIDTH - 440, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (167, 139, 250), 1)

            cv2.imshow("AI Multi-Object Trajectory & Speed Estimator", frame)

            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
            elif key == ord(' '):
                self.switch_mode()
            elif key == ord('h'):
                self.show_heatmap = not self.show_heatmap
            elif key == ord('c'):
                self.tracker = MultiObjectTracker()
                self.heatmap.fill(0)
                self.recorded_speeds = []
                print("Tracks and heatmap cleared.")

        if self.cap:
            self.cap.release()
        cv2.destroyAllWindows()

if __name__ == "__main__":
    app = SpeedEstimatorApp()
    app.run()
