# object class
import RT_utility as rtu
import math

class Object:
    def __init__(self) -> None:
        pass

    def intersect(self, rRay, cInterval):
        pass

class Sphere(Object):
    def __init__(self, vCenter, fRadius, mMat=None) -> None:
        super().__init__()
        self.center = vCenter
        self.radius = fRadius
        self.material = mMat

    def add_material(self, mMat):
        self.material = mMat

    def printInfo(self):
        self.center.printout()        
    
    # Assignment 1
    def intersect(self, rRay, cInterval):
        
        # find roots of the quadratic solution.
        # |O + tD - C|^2 = r^2  ->  a*t^2 + 2*half_b*t + c = 0
        oc = rRay.getOrigin() - self.center
        a = rRay.getDirection().len_squared()
        half_b = rtu.Vec3.dot_product(oc, rRay.getDirection())
        c = oc.len_squared() - self.radius*self.radius
        discriminant = half_b*half_b - a*c
        if discriminant < 0:
            return None
        sqrt_disc = math.sqrt(discriminant)

        # check if the positive root is in the interval
        # try the nearer root first, then the farther one.
        root = (-half_b - sqrt_disc) / a
        if not cInterval.surrounds(root):
            root = (-half_b + sqrt_disc) / a
            if not cInterval.surrounds(root):
                return None

        # generate and return a hit info
        hit_t = root
        hit_point = rRay.at(root)
        hit_normal = (hit_point - self.center) / self.radius
        hinfo = rtu.Hitinfo(hit_point, hit_normal, hit_t, self.material)
        hinfo.set_face_normal(rRay, hit_normal) 
        return hinfo

# Ax + By + Cz = D
class Quad(Object):
    def __init__(self, vQ, vU, vV, mMat=None) -> None:
        super().__init__()
        self.Qpoint = vQ
        self.Uvec = vU
        self.Vvec = vV
        self.material = mMat

        # Assignment 2
        # calculating quad parameters 
        # plane equation: normal . P = D
        self.uxv = rtu.Vec3.cross_product(self.Uvec, self.Vvec)
        self.normal = rtu.Vec3.unit_vector(self.uxv)
        self.D = rtu.Vec3.dot_product(self.normal, self.Qpoint)
        # w = n / (n . n), used to find the coordinates of a point on the plane
        self.Wvec = self.uxv / self.uxv.len_squared()

    def add_material(self, mMat):
        self.material = mMat

    # Assignment 3
    def intersect(self, rRay, cInterval):
        
        # if the ray is parallel to the plane
        denom = rtu.Vec3.dot_product(self.normal, rRay.getDirection())
        if rtu.Interval.near_zero(denom):
            return None

        # if the ray hits the plane.
        t = (self.D - rtu.Vec3.dot_product(self.normal, rRay.getOrigin())) / denom
        if not cInterval.contains(t):
            return None

        # determine if the intersection point lies on the quad's plane.
        # P = Q + alpha*u + beta*v, inside the quad when alpha and beta are in [0, 1]
        planar_hit = rRay.at(t) - self.Qpoint
        alpha = rtu.Vec3.dot_product(self.Wvec, rtu.Vec3.cross_product(planar_hit, self.Vvec))
        beta = rtu.Vec3.dot_product(self.Wvec, rtu.Vec3.cross_product(self.Uvec, planar_hit))
        if self.is_interior(alpha, beta) is None:
            return None

        # generate and return a hit info
        hit_t = t
        hit_point = rRay.at(t)
        hit_normal = self.normal
        hinfo = rtu.Hitinfo(hit_point, hit_normal, hit_t, self.material)
        hinfo.set_face_normal(rRay, hit_normal)
        return hinfo

    def is_interior(self, fa, fb):
        delta = 0   
        if (fa<delta) or (1.0<fa) or (fb<delta) or (1.0<fb):
            return None

        return True


class Triangle(Object):
    def __init__(self) -> None:
        super().__init__()

    def intersect(self, rRay, cInterval):
        return super().intersect(rRay, cInterval)
    

    