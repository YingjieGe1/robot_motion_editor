from flask import Flask, render_template, request, jsonify, send_file
import numpy as np
import os
import io
import xml.etree.ElementTree as ET
import uuid

app = Flask(__name__)
UPLOADED_ARCHIVES = {}
CSV_BASE_POS_DIM = 3
CSV_BASE_QUAT_DIM = 4


def _debug_print(tag, payload=None):
    payload = payload or {}
    print(f"[motion-editor:{tag}] {payload}", flush=True)


def _list_robot_files():
    static_root = os.path.abspath('static')
    robot_files = []
    for root, _, files in os.walk(static_root):
        for filename in files:
            lower = filename.lower()
            if not (lower.endswith('.urdf') or lower.endswith('.xml')):
                continue
            abs_path = os.path.join(root, filename)
            rel_path = os.path.relpath(abs_path, static_root).replace(os.sep, '/')
            robot_files.append(rel_path)
    return sorted(robot_files)

X2_29_DOF_JOINT_NAMES = [
    'left_hip_pitch_joint',
    'left_hip_roll_joint',
    'left_hip_yaw_joint',
    'left_knee_joint',
    'left_ankle_pitch_joint',
    'left_ankle_roll_joint',
    'right_hip_pitch_joint',
    'right_hip_roll_joint',
    'right_hip_yaw_joint',
    'right_knee_joint',
    'right_ankle_pitch_joint',
    'right_ankle_roll_joint',
    'waist_yaw_joint',
    'waist_pitch_joint',
    'waist_roll_joint',
    'left_shoulder_pitch_joint',
    'left_shoulder_roll_joint',
    'left_shoulder_yaw_joint',
    'left_elbow_joint',
    'left_wrist_yaw_joint',
    'left_wrist_pitch_joint',
    'left_wrist_roll_joint',
    'right_shoulder_pitch_joint',
    'right_shoulder_roll_joint',
    'right_shoulder_yaw_joint',
    'right_elbow_joint',
    'right_wrist_yaw_joint',
    'right_wrist_pitch_joint',
    'right_wrist_roll_joint',
]

GP02_V3_24_DOF_JOINT_NAMES = [
    'left_hip_pitch_joint',
    'left_hip_roll_joint',
    'left_hip_yaw_joint',
    'left_knee_joint',
    'left_ankle_pitch_joint',
    'left_ankle_roll_joint',
    'right_hip_pitch_joint',
    'right_hip_roll_joint',
    'right_hip_yaw_joint',
    'right_knee_joint',
    'right_ankle_pitch_joint',
    'right_ankle_roll_joint',
    'waist_yaw_joint',
    'waist_roll_joint',
    'left_shoulder_pitch_joint',
    'left_shoulder_roll_joint',
    'left_shoulder_yaw_joint',
    'left_elbow_joint',
    'left_elbow_yaw_joint',
    'right_shoulder_pitch_joint',
    'right_shoulder_roll_joint',
    'right_shoulder_yaw_joint',
    'right_elbow_joint',
    'right_elbow_yaw_joint',
]

# Ensure static folder exists for URDFs
if not os.path.exists('static'):
    os.makedirs('static')


@app.post('/debug_log')
def debug_log():
    payload = request.get_json(silent=True) or {}
    tag = payload.get('tag', 'frontend')
    _debug_print(tag, payload)
    return jsonify({'ok': True})


@app.get('/list_robot_files')
def list_robot_files():
    return jsonify({
        'files': _list_robot_files(),
        'default': 'agibot_x2/x2_ultra_simple_collision.urdf',
    })


def _safe_joint_names_from_urdf(urdf_name):
    if not urdf_name:
        return None

    urdf_path = os.path.abspath(os.path.join('static', urdf_name))
    static_root = os.path.abspath('static')
    if not urdf_path.startswith(static_root) or not os.path.exists(urdf_path):
        return None

    try:
        root = ET.parse(urdf_path).getroot()
        return [
            joint.attrib['name']
            for joint in root.findall('joint')
            if joint.attrib.get('type') != 'fixed'
        ]
    except Exception:
        return None


def _canonical_joint_names_for_robot(urdf_name, joint_count):
    normalized = urdf_name.replace('\\', '/').lower() if urdf_name else ''
    if 'agibot_x2' in normalized and joint_count == len(X2_29_DOF_JOINT_NAMES):
        return X2_29_DOF_JOINT_NAMES
    if 'gp02_v3' in normalized and joint_count == len(GP02_V3_24_DOF_JOINT_NAMES):
        return GP02_V3_24_DOF_JOINT_NAMES
    if not normalized and joint_count == len(GP02_V3_24_DOF_JOINT_NAMES):
        return GP02_V3_24_DOF_JOINT_NAMES

    return None


def _infer_joint_names(data, urdf_name=None):
    if 'joint_names' in data.files:
        return data['joint_names'].tolist(), False

    joint_pos = _extract_joint_pos(data)
    joint_count = int(joint_pos.shape[1]) if joint_pos is not None and joint_pos.ndim > 1 else 0
    canonical_joint_names = _canonical_joint_names_for_robot(urdf_name, joint_count)
    if canonical_joint_names:
        return canonical_joint_names, True

    urdf_joint_names = _safe_joint_names_from_urdf(urdf_name)
    if urdf_joint_names and len(urdf_joint_names) == joint_count:
        return urdf_joint_names, True

    return [f'joint_{i}' for i in range(joint_count)], True


def _extract_first_available(data, *keys):
    for key in keys:
        if key in data.files:
            return data[key]
    return None


def _extract_joint_pos(data):
    return _extract_first_available(data, 'joint_pos', 'dof_pos')


def _extract_base_pos(data):
    return _extract_first_available(data, 'base_pos_w', 'root_pos')


def _extract_base_quat(data):
    if 'base_quat_w' in data.files:
        return data['base_quat_w']
    if 'root_rot' in data.files:
        root_rot = data['root_rot']
        if root_rot.ndim == 2 and root_rot.shape[1] == 4:
            # Many source motion files store quaternions as xyzw, while the editor uses wxyz.
            return root_rot[:, [3, 0, 1, 2]]
        return root_rot
    return None


def _extract_framerate(data):
    framerate = _extract_first_available(data, 'framerate', 'fps')
    return float(framerate) if framerate is not None else 30.0


def _csv_quat_order_for_motion(urdf_name, joint_count):
    canonical_joint_names = _canonical_joint_names_for_robot(urdf_name, joint_count)
    if canonical_joint_names == GP02_V3_24_DOF_JOINT_NAMES:
        return 'xyzw'
    return 'wxyz'


def _load_csv_motion(file_storage, urdf_name=None):
    file_storage.stream.seek(0)
    matrix = np.loadtxt(file_storage.stream, delimiter=',')
    matrix = np.atleast_2d(matrix)

    min_columns = CSV_BASE_POS_DIM + CSV_BASE_QUAT_DIM + 1
    if matrix.ndim != 2 or matrix.shape[1] < min_columns:
        raise ValueError(
            f"CSV must have at least {min_columns} columns: "
            "3 base position + 4 base quaternion + joint columns"
        )

    base_end = CSV_BASE_POS_DIM
    quat_end = base_end + CSV_BASE_QUAT_DIM
    joint_count = int(matrix.shape[1] - quat_end)
    quat_order = _csv_quat_order_for_motion(urdf_name, joint_count)
    base_quat_w = matrix[:, base_end:quat_end]
    if quat_order == 'xyzw':
        base_quat_w = base_quat_w[:, [3, 0, 1, 2]]

    return {
        'base_pos_w': matrix[:, :base_end],
        'base_quat_w': base_quat_w,
        'joint_pos': matrix[:, quat_end:],
        'framerate': np.asarray(30.0, dtype=np.float32),
        'quat_order': quat_order,
    }


def _materialize_npz_data(data):
    return {
        key: np.array(data[key], copy=True)
        for key in data.files
    }


def _convert_to_original_dtype(values, original_array):
    return np.asarray(values, dtype=original_array.dtype if hasattr(original_array, 'dtype') else None)


def _restore_original_archive(session, edited_data):
    if session.get('format') == 'csv':
        joint_pos = np.asarray(edited_data['joint_pos'], dtype=np.float64)
        base_pos_w = np.asarray(edited_data['base_pos_w'], dtype=np.float64)
        base_quat_w = np.asarray(edited_data['base_quat_w'], dtype=np.float64)
        if session.get('csv_quat_order') == 'xyzw':
            base_quat_w = base_quat_w[:, [1, 2, 3, 0]]
        return np.concatenate([base_pos_w, base_quat_w, joint_pos], axis=1)

    original_data = {
        key: np.array(value, copy=True)
        for key, value in session['original_data'].items()
    }

    if 'joint_pos' in original_data:
        original_data['joint_pos'] = _convert_to_original_dtype(edited_data['joint_pos'], original_data['joint_pos'])
    elif 'dof_pos' in original_data:
        original_data['dof_pos'] = _convert_to_original_dtype(edited_data['joint_pos'], original_data['dof_pos'])

    if 'base_pos_w' in original_data:
        original_data['base_pos_w'] = _convert_to_original_dtype(edited_data['base_pos_w'], original_data['base_pos_w'])
    elif 'root_pos' in original_data:
        original_data['root_pos'] = _convert_to_original_dtype(edited_data['base_pos_w'], original_data['root_pos'])

    if 'base_quat_w' in original_data:
        original_data['base_quat_w'] = _convert_to_original_dtype(edited_data['base_quat_w'], original_data['base_quat_w'])
    elif 'root_rot' in original_data:
        # Restore source files that store quaternions as xyzw.
        root_rot_xyzw = np.asarray(edited_data['base_quat_w'])[:, [1, 2, 3, 0]]
        original_data['root_rot'] = _convert_to_original_dtype(root_rot_xyzw, original_data['root_rot'])

    if 'framerate' in original_data and 'framerate' in edited_data:
        original_data['framerate'] = np.asarray(edited_data['framerate'], dtype=original_data['framerate'].dtype)
    elif 'fps' in original_data and 'framerate' in edited_data:
        original_data['fps'] = np.asarray(edited_data['framerate'], dtype=original_data['fps'].dtype)

    if 'joint_names' in original_data and 'joint_names' in edited_data:
        original_data['joint_names'] = np.asarray(edited_data['joint_names'], dtype=original_data['joint_names'].dtype)

    return original_data

@app.route('/')
def index():
    return render_template(
        'index.html',
        robot_files=_list_robot_files(),
        default_urdf='agibot_x2/x2_ultra_simple_collision.urdf',
    )

@app.route('/upload_motion', methods=['POST'])
def upload_motion():
    if 'file' not in request.files:
        return jsonify({'error': 'No file part'}), 400
    
    file = request.files['file']
    
    try:
        filename = (file.filename or '').lower()
        upload_format = 'csv' if filename.endswith('.csv') else 'npz'

        if upload_format == 'csv':
            csv_data = _load_csv_motion(file, request.form.get('urdf_name'))
            joint_pos = csv_data['joint_pos']
            base_pos_w = csv_data['base_pos_w']
            base_quat_w = csv_data['base_quat_w']
            joint_count = int(joint_pos.shape[1])
            canonical_joint_names = _canonical_joint_names_for_robot(request.form.get('urdf_name'), joint_count)
            if canonical_joint_names:
                joint_names = canonical_joint_names
                inferred_joint_names = True
            else:
                urdf_joint_names = _safe_joint_names_from_urdf(request.form.get('urdf_name'))
                if urdf_joint_names and len(urdf_joint_names) == joint_count:
                    joint_names = urdf_joint_names
                    inferred_joint_names = True
                else:
                    joint_names = [f'joint_{i}' for i in range(joint_count)]
                    inferred_joint_names = True
            framerate = float(csv_data['framerate'])
            archive_data = csv_data
        else:
            # Load the NPZ content directly from memory
            data = np.load(file, allow_pickle=True)
            joint_pos = _extract_joint_pos(data)
            base_pos_w = _extract_base_pos(data)
            base_quat_w = _extract_base_quat(data)

            if joint_pos is None:
                return jsonify({'error': "Missing joint data: expected 'joint_pos' or 'dof_pos'"}), 400
            if base_pos_w is None:
                return jsonify({'error': "Missing base position: expected 'base_pos_w' or 'root_pos'"}), 400
            if base_quat_w is None:
                return jsonify({'error': "Missing base rotation: expected 'base_quat_w' or 'root_rot'"}), 400

            joint_names, inferred_joint_names = _infer_joint_names(data, request.form.get('urdf_name'))
            framerate = _extract_framerate(data)
            archive_data = _materialize_npz_data(data)

        urdf_joint_names = _safe_joint_names_from_urdf(request.form.get('urdf_name'))
        joint_mapping_note = None
        if urdf_joint_names and len(urdf_joint_names) != len(joint_names):
            if joint_names == GP02_V3_24_DOF_JOINT_NAMES:
                joint_mapping_note = (
                    f"Loaded GP02-V3 motion with {len(joint_names)} joints, but the current URDF has "
                    f"{len(urdf_joint_names)} joints. For correct joint animation, load "
                    "'gp02_v3/gp02_v3_complex_collision.urdf' first."
                )
            else:
                joint_mapping_note = (
                    f"Loaded {len(joint_names)} motion joints, but URDF has {len(urdf_joint_names)} joints. "
                    "Base motion can still preview, but joint animation may not match the robot."
                )

        session_id = str(uuid.uuid4())
        UPLOADED_ARCHIVES[session_id] = {
            'original_data': archive_data,
            'original_filename': file.filename or 'edited_motion.npz',
            'format': upload_format,
            'csv_quat_order': archive_data.get('quat_order') if upload_format == 'csv' else None,
        }
        
        response_data = {
            'session_id': session_id,
            'original_filename': file.filename or 'edited_motion.npz',
            'joint_names': joint_names,
            'joint_pos': joint_pos.tolist(),
            'base_pos_w': base_pos_w.tolist(),
            'base_quat_w': base_quat_w.tolist(),
            'num_frames': len(joint_pos),
            'framerate': framerate,
            'inferred_joint_names': inferred_joint_names,
            'source_format': upload_format,
            'joint_mapping_note': joint_mapping_note,
        }
        
        return jsonify(response_data)

    except Exception as e:
        # This catches the "KeyError" if the file doesn't have the right names
        return jsonify({'error': str(e)}), 500
    
@app.route('/save_motion', methods=['POST'])
def save_motion():
    try:
        # 1. Get JSON data from the frontend
        data = request.json
        
        if not data:
            return jsonify({"error": "No data received"}), 400
        session_id = data.get('session_id')
        session = UPLOADED_ARCHIVES.get(session_id)
        if not session:
            return jsonify({"error": "Upload session expired. Please re-upload the original NPZ before saving."}), 400

        output_dict = _restore_original_archive(session, data)

        # 3. Write to an in-memory buffer (like a virtual file)
        memory_file = io.BytesIO()
        if session.get('format') == 'csv':
            np.savetxt(memory_file, output_dict, delimiter=',', fmt='%.18e')
        else:
            np.savez(memory_file, **output_dict)
        memory_file.seek(0)

        # 4. Send the file back to the browser
        return send_file(
            memory_file,
            mimetype='text/csv' if session.get('format') == 'csv' else 'application/octet-stream',
            as_attachment=True,
            download_name=session['original_filename']
        )

    except Exception as e:
        print(f"Error saving NPZ: {e}")
        return jsonify({"error": str(e)}), 500

if __name__ == '__main__':
    app.run(debug=True, port=5000)
