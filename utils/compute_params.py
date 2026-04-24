
def compute_theta_dot(orbital_radius):
    MARS_MU = 42827.3 # [km3*s-1]
    return (MARS_MU / (orbital_radius**3))**(0.5)


if __name__ == "__main__":
    LMO_RADIUS__KM = 3796.19
    GMO_RADIUS__KM = 20424.2
    
    print(f"#define LMO_THETA_DOT {compute_theta_dot(LMO_RADIUS__KM)}")
    print(f"#define GMO_THETA_DOT {compute_theta_dot(GMO_RADIUS__KM)}")
