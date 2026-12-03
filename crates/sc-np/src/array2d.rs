//! Lightweight 2-D row-major array (`Array2`) matching `numpy.ndarray` semantics.

/// Row-major 2-D `f64` array (`rows` x `cols`).
#[derive(Debug, Clone, PartialEq)]
pub struct Array2 {
    pub rows: usize,
    pub cols: usize,
    pub data: Vec<f64>,
}

impl Array2 {
    pub fn new(rows: usize, cols: usize, data: Vec<f64>) -> Self {
        assert_eq!(
            rows * cols,
            data.len(),
            "Array2 shape mismatch: {rows}x{cols} != {}",
            data.len()
        );
        Self { rows, cols, data }
    }

    pub fn zeros(rows: usize, cols: usize) -> Self {
        Self {
            rows,
            cols,
            data: vec![0.0; rows * cols],
        }
    }

    pub fn ones(rows: usize, cols: usize) -> Self {
        Self {
            rows,
            cols,
            data: vec![1.0; rows * cols],
        }
    }

    pub fn full(rows: usize, cols: usize, val: f64) -> Self {
        Self {
            rows,
            cols,
            data: vec![val; rows * cols],
        }
    }

    pub fn eye(n: usize) -> Self {
        let mut a = Self::zeros(n, n);
        for i in 0..n {
            a.set(i, i, 1.0);
        }
        a
    }

    pub fn from_rows(rows_data: &[Vec<f64>]) -> Self {
        let rows = rows_data.len();
        let cols = rows_data.first().map_or(0, Vec::len);
        let mut data = Vec::with_capacity(rows * cols);
        for r in rows_data {
            assert_eq!(r.len(), cols, "ragged rows in Array2::from_rows");
            data.extend_from_slice(r);
        }
        Self { rows, cols, data }
    }

    pub fn from_vec3(pts: &[[f64; 3]]) -> Self {
        let mut data = Vec::with_capacity(pts.len() * 3);
        for p in pts {
            data.extend_from_slice(p);
        }
        Self {
            rows: pts.len(),
            cols: 3,
            data,
        }
    }

    pub fn from_vec2(pts: &[[f64; 2]]) -> Self {
        let mut data = Vec::with_capacity(pts.len() * 2);
        for p in pts {
            data.extend_from_slice(p);
        }
        Self {
            rows: pts.len(),
            cols: 2,
            data,
        }
    }

    #[inline]
    pub fn shape(&self) -> (usize, usize) {
        (self.rows, self.cols)
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.data.is_empty()
    }

    #[inline]
    pub fn get(&self, r: usize, c: usize) -> f64 {
        self.data[r * self.cols + c]
    }

    #[inline]
    pub fn set(&mut self, r: usize, c: usize, val: f64) {
        self.data[r * self.cols + c] = val;
    }

    #[inline]
    pub fn row(&self, r: usize) -> &[f64] {
        let start = r * self.cols;
        &self.data[start..start + self.cols]
    }

    #[inline]
    pub fn row_mut(&mut self, r: usize) -> &mut [f64] {
        let start = r * self.cols;
        &mut self.data[start..start + self.cols]
    }

    pub fn col(&self, c: usize) -> Vec<f64> {
        (0..self.rows).map(|r| self.get(r, c)).collect()
    }

    pub fn transpose(&self) -> Self {
        let mut out = Self::zeros(self.cols, self.rows);
        for r in 0..self.rows {
            for c in 0..self.cols {
                out.set(c, r, self.get(r, c));
            }
        }
        out
    }

    pub fn reshape(&self, new_rows: usize, new_cols: usize) -> Self {
        assert_eq!(new_rows * new_cols, self.data.len());
        Self {
            rows: new_rows,
            cols: new_cols,
            data: self.data.clone(),
        }
    }

    /// Matrix multiplication `self @ rhs`.
    pub fn matmul(&self, rhs: &Array2) -> Self {
        assert_eq!(
            self.cols, rhs.rows,
            "matmul dimension mismatch: ({}x{}) @ ({}x{})",
            self.rows, self.cols, rhs.rows, rhs.cols
        );
        let mut out = Self::zeros(self.rows, rhs.cols);
        for i in 0..self.rows {
            for j in 0..rhs.cols {
                let mut acc = 0.0;
                for k in 0..self.cols {
                    acc += self.get(i, k) * rhs.get(k, j);
                }
                out.set(i, j, acc);
            }
        }
        out
    }

    /// Matrix-vector multiplication `self @ v`.
    pub fn matvec(&self, v: &[f64]) -> Vec<f64> {
        assert_eq!(self.cols, v.len());
        let mut out = Vec::with_capacity(self.rows);
        for i in 0..self.rows {
            let mut acc = 0.0;
            for k in 0..self.cols {
                acc += self.get(i, k) * v[k];
            }
            out.push(acc);
        }
        out
    }

    /// Index rows by an index slice: `arr[indices]`.
    pub fn take_rows(&self, indices: &[usize]) -> Self {
        let mut data = Vec::with_capacity(indices.len() * self.cols);
        for &idx in indices {
            data.extend_from_slice(self.row(idx));
        }
        Self {
            rows: indices.len(),
            cols: self.cols,
            data,
        }
    }
}

/// Row-major 2-D `i64` array (`rows` x `cols`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Array2i {
    pub rows: usize,
    pub cols: usize,
    pub data: Vec<i64>,
}

impl Array2i {
    pub fn new(rows: usize, cols: usize, data: Vec<i64>) -> Self {
        assert_eq!(rows * cols, data.len());
        Self { rows, cols, data }
    }

    #[inline]
    pub fn get(&self, r: usize, c: usize) -> i64 {
        self.data[r * self.cols + c]
    }

    #[inline]
    pub fn row(&self, r: usize) -> &[i64] {
        let start = r * self.cols;
        &self.data[start..start + self.cols]
    }
}
