
pub type Vec3 = [f64; 3];
pub type Mat3 = [[f64; 3]; 3];
pub type Quat = [f64; 4];

pub fn cross_any(a_any: Vec3, b_any: Vec3) -> Vec3 {
    [
        a_any[1] * b_any[2] - a_any[2] * b_any[1],
        a_any[2] * b_any[0] - a_any[0] * b_any[2],
        a_any[0] * b_any[1] - a_any[1] * b_any[0],
    ]
}

pub fn mat_vec_any(m_any: &Mat3, v_any: Vec3) -> Vec3 {
    [
        m_any[0][0] * v_any[0] + m_any[0][1] * v_any[1] + m_any[0][2] * v_any[2],
        m_any[1][0] * v_any[0] + m_any[1][1] * v_any[1] + m_any[1][2] * v_any[2],
        m_any[2][0] * v_any[0] + m_any[2][1] * v_any[1] + m_any[2][2] * v_any[2],
    ]
}

pub fn mat_t_vec_any(m_any: &Mat3, v_any: Vec3) -> Vec3 {
    [
        m_any[0][0] * v_any[0] + m_any[1][0] * v_any[1] + m_any[2][0] * v_any[2],
        m_any[0][1] * v_any[0] + m_any[1][1] * v_any[1] + m_any[2][1] * v_any[2],
        m_any[0][2] * v_any[0] + m_any[1][2] * v_any[1] + m_any[2][2] * v_any[2],
    ]
}

pub fn mat_inv_any(m_any: &Mat3) -> Mat3 {
    let c = [
        [
            m_any[1][1] * m_any[2][2] - m_any[1][2] * m_any[2][1],
            m_any[0][2] * m_any[2][1] - m_any[0][1] * m_any[2][2],
            m_any[0][1] * m_any[1][2] - m_any[0][2] * m_any[1][1],
        ],
        [
            m_any[1][2] * m_any[2][0] - m_any[1][0] * m_any[2][2],
            m_any[0][0] * m_any[2][2] - m_any[0][2] * m_any[2][0],
            m_any[0][2] * m_any[1][0] - m_any[0][0] * m_any[1][2],
        ],
        [
            m_any[1][0] * m_any[2][1] - m_any[1][1] * m_any[2][0],
            m_any[0][1] * m_any[2][0] - m_any[0][0] * m_any[2][1],
            m_any[0][0] * m_any[1][1] - m_any[0][1] * m_any[1][0],
        ],
    ];
    let det = m_any[0][0] * c[0][0] + m_any[0][1] * c[1][0] + m_any[0][2] * c[2][0];
    let mut inv = c;
    for row in inv.iter_mut() {
        for x in row.iter_mut() {
            *x /= det;
        }
    }
    inv
}

pub fn quat_mul_quat(a_quat: Quat, b_quat: Quat) -> Quat {
    [
        a_quat[0] * b_quat[0] - a_quat[1] * b_quat[1] - a_quat[2] * b_quat[2] - a_quat[3] * b_quat[3],
        a_quat[0] * b_quat[1] + a_quat[1] * b_quat[0] + a_quat[2] * b_quat[3] - a_quat[3] * b_quat[2],
        a_quat[0] * b_quat[2] - a_quat[1] * b_quat[3] + a_quat[2] * b_quat[0] + a_quat[3] * b_quat[1],
        a_quat[0] * b_quat[3] + a_quat[1] * b_quat[2] - a_quat[2] * b_quat[1] + a_quat[3] * b_quat[0],
    ]
}

pub fn quat_length_ratio(q_quat: Quat) -> f64 {
    (q_quat[0] * q_quat[0] + q_quat[1] * q_quat[1] + q_quat[2] * q_quat[2] + q_quat[3] * q_quat[3]).sqrt()
}

pub fn rot_matrix_norm(q_quat: Quat) -> Mat3 {
    let [w, x, y, z] = q_quat;
    [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ]
}
