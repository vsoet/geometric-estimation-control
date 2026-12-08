import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import zipfile
import fetch
import numpy as np
import validate as v

class Audit(unittest.TestCase):
    def test_body_frame_conversion(self):
        r=v.exp(np.array([.3,-.2,.17]))
        rb=v.exp(np.array([-.21,.2,.1]))
        rounded=np.eye(4)
        rounded[:3,:3]=np.round(rb,5)
        p,defect=v.t_bs({"T_BS":{"data":rounded.ravel().tolist()}})
        self.assertGreater(defect,0.)
        self.assertLess(np.linalg.norm(r@rb@p.T-r),2e-5)

    def test_attitude_and_bias_jacobian(self):
        r=v.exp(np.array([-.07,.09,-.15]));b=np.array([.01,-.02,.03])
        w=np.array([.25,-.5,.16]);dt=.04
        angle=(w-b)*dt;end=r@v.exp(angle)
        f=np.column_stack((v.exp(angle).T,-dt*v.jr(angle)))
        eps=2e-6
        for j in range(6):
            u=np.eye(6)[j]*eps
            plus=r@v.exp(u[:3])@v.exp((w-b-u[3:])*dt)
            minus=r@v.exp(-u[:3])@v.exp((w-b+u[3:])*dt)
            est=(v.log(end.T@plus)-v.log(end.T@minus))/(2*eps)
            np.testing.assert_allclose(est,f[:,j],atol=1e-9,rtol=0)

    def test_integrated_noise(self):
        for h in (.001,.005,.02):
            q=v.q_matrix(h,1.7e-4,2e-4)
            np.testing.assert_allclose(q,q.T,atol=1e-20)
            self.assertGreater(np.linalg.eigvalsh(q).min(),0.)
            self.assertLess(q[0,3],0.)

    def test_constant_gyro_and_exact_observation(self):
        axis=np.array([0.,0.,.2])
        for cls in (v.Mekf,v.Ukf):
            f=cls(np.eye(3),1.7e-4, .005, 2e-4)
            for j in range(200):
                f.propagate(axis,.005)
                if (j+1)%10==0:f.observe(v.exp(axis*((j+1)*.005)))
            self.assertLess(np.linalg.norm(v.log(f.r.T@v.exp(axis))),2e-5)
            self.assertLess(np.linalg.norm(f.b),2e-5)
            self.assertGreater(np.linalg.eigvalsh(f.p).min(),0)

    def test_integer_clock_and_input_tamper(self):
        with tempfile.TemporaryDirectory() as root:
            p=Path(root); f=p/"x.csv"
            start=1403715273262142976
            f.write_text(f"#timestamp, gyro\n{start},0\n{start+1},1\n")
            t,d=v.read_rows(f,1)
            self.assertEqual(int(t[1]-t[0]),1)
            (p/"provenance.json").write_text(json.dumps({"members":{"x.csv":{"sha256":"bad"}}}))
            with self.assertRaises(ValueError):v.verify_inputs(p)

    def test_fetch_rejects_wrong_archive_without_writing_inputs(self):
        with tempfile.TemporaryDirectory() as root:
            base=Path(root)
            inp=base/"test.zip"
            dest=base/"data"
            with zipfile.ZipFile(inp,"w") as archive:
                for name in fetch.MEMBERS:
                    archive.writestr(name,b"incorrect bytes")
            with patch("sys.argv",["fetch.py","--zip",str(inp),"--dataset",str(dest)]):
                with self.assertRaisesRegex(ValueError,"unexpected input SHA-256"):
                    fetch.main()
            self.assertFalse(dest.exists())

    def test_recorded_roles_if_input_present(self):
        data=Path("data")
        if not (data/"provenance.json").exists():
            self.skipTest("recorded source files not fetched")
        v.verify_inputs(data)
        t,imu,g0,up,ref,m=v.prepare(data)
        self.assertFalse(set(up)&set(ref))
        self.assertEqual(m["window_end_ns"]-m["window_start_ns"],60_000_000_000)
        self.assertGreater(m["reference_samples"],4700)
        self.assertGreater(m["imu_samples_in_window"],11990)
        self.assertLess(np.linalg.norm(m["vicon_calibration_vb"]),1.733)

if __name__=="__main__":unittest.main()
