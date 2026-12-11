"""Synchronisation fermée des roues sur encodeurs : PI vitesse existants + cap.
G = roue droite physique ; D = roue gauche physique. Aucune caméra ni réseau.
"""
import argparse,csv,json,sys,time
from pathlib import Path
from datetime import datetime,timezone
import numpy as np
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT/'materiel'))
from acquisition import DemoLink
from trajectoire import integrate
CFG=json.loads((ROOT/'config/geometrie.json').read_text())

class Synchronisation:
    def __init__(self,track=.4,kp=.6,ki=.2,k_cap=.8,tau=.25,max_correction=.12):
        self.track=track;self.kp=kp;self.ki=ki;self.k_cap=k_cap;self.tau=tau;self.max_correction=max_correction
        self.reset()
    def reset(self):
        self.filtered=0.;self.integral=0.;self.last_correction=0.;self.detail={}
    def command(self,speed,measured_wheels,yaw,dt,braking=False):
        wheels=np.asarray(measured_wheels,float)
        if wheels.shape!=(2,) or not np.isfinite(np.r_[wheels,speed,yaw,dt]).all() or dt<=0:
            raise ValueError('Mesure de synchronisation invalide')
        if speed<=0:self.reset();return np.zeros(2)
        omega=(wheels[0]-wheels[1])/self.track
        self.filtered+=dt/(self.tau+dt)*(omega-self.filtered)
        limit=min(self.max_correction,1.6*speed/self.track)
        candidate=float(np.clip(self.integral-self.ki*self.filtered*dt,-.04,.04)) if speed>.025 and not braking else self.integral
        proposal=-self.kp*self.filtered+candidate-self.k_cap*yaw
        # Anti-emballement intégral à la saturation.
        if abs(proposal)<=limit or (proposal>limit and self.filtered>0) or (proposal<-limit and self.filtered<0):self.integral=candidate
        correction=float(np.clip(-self.kp*self.filtered+self.integral-self.k_cap*yaw,-limit,limit))
        self.last_correction=correction
        command=np.array([speed,correction])
        targets=np.array([speed+self.track*correction/2,speed-self.track*correction/2])
        self.detail=dict(omega_brut=float(omega),omega_filtre=float(self.filtered),integrale=float(self.integral),cibles_canaux_G_D=targets.tolist())
        return command

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--execute',action='store_true');p.add_argument('--demo',action='store_true');p.add_argument('--port',default='/dev/ttyACM0')
    p.add_argument('--vitesse',type=float,default=.10);p.add_argument('--duree',type=float,default=4.)
    p.add_argument('--distance',type=float,default=None,help='Distance de translation au sol en m ; sans cette option, essai chronométré')
    p.add_argument('--sans-synchro',action='store_true',help='Référence : PI individuels seuls, omega demandé nul')
    p.add_argument('--kp-omega',type=float,default=.6);p.add_argument('--ki-omega',type=float,default=.2);p.add_argument('--kp-cap',type=float,default=.8)
    a=p.parse_args()
    if a.execute==a.demo:p.error('Choisir --execute ou --demo')
    if not np.isfinite([a.vitesse,a.duree,a.kp_omega,a.ki_omega,a.kp_cap]).all():p.error('Paramètres non finis')
    if not .03<=a.vitesse<=.15 or not 2<=a.duree<=8:p.error('Vitesse 0,03–0,15 m/s ; durée 2–8 s')
    if not 0<=a.kp_omega<=2 or not 0<=a.ki_omega<=1 or not 0<=a.kp_cap<=2:p.error('Gains hors limites')
    if a.distance is not None and (not np.isfinite(a.distance) or not .1<=a.distance<=1):p.error('Distance 0,1–1 m')
    folder=ROOT/'donnees/synchronisation'/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ');folder.mkdir(parents=True)
    config=dict(arguments=vars(a),geometrie=CFG,association_physique={'G':'droite','D':'gauche'},boucle='PI individuels Arduino conservés ; retour omega encodeurs filtré, intégrale et erreur de cap au PC ; aucun biais fixe',mesures='Vitesses encodeurs brutes conservées ; filtre réservé au calcul de correction',objectif='Omega moyen proche de zéro, pas une égalité numérique à chaque compte encodeur')
    (folder/'configuration.json').write_text(json.dumps(config,indent=2));print('Mesures :',folder,flush=True)
    print('G = roue droite ; D = roue gauche. '+('PI individuels seuls.' if a.sans_synchro else 'Synchronisation omega et cap active.'),flush=True)
    control=Synchronisation(CFG['entraxe_m'],a.kp_omega,a.ki_omega,a.kp_cap)
    link=None;rows=[];pose=np.zeros(3);wheels=np.zeros(2);measured=np.zeros(2);command=np.zeros(2);last_encoder=0.;reason='ERREUR';started=None;stable=0
    fields=['t_s','dt_encodeur_s','G_droite_m_s','D_gauche_m_s','v_mesure_m_s','omega_brut_rad_s','omega_filtre_rad_s','theta_odo_rad','x_odo_m','y_odo_m','v_demande_m_s','omega_demande_rad_s','G_cible_m_s','D_cible_m_s','integrale_omega']
    with (folder/'mesures.csv').open('w',newline='') as file:
        writer=csv.writer(file);writer.writerow(fields)
        try:
            if a.demo:link=DemoLink()
            else:
                from liaison import Liaison
                link=Liaison(a.port,CFG,folder/'serie.jsonl',execute=True,omega_sign=-1)
            deadline=time.monotonic()+12
            while not (link.ready and link.geometry_ok and last_encoder and time.monotonic()-last_encoder<.5):
                if link.failure:raise RuntimeError(link.failure)
                for stamp,velocity,wh,dt in link.take():last_encoder=stamp
                if time.monotonic()>deadline:raise RuntimeError('Arduino/encodeurs non prêts')
                time.sleep(.02)
            started=time.monotonic();deadline=started;last_print=0.;command=np.array([min(a.vitesse,.03),0.]);speed=command[0];previous=started;wrong=0
            print('Cible commune | droite G | gauche D | omega brut | omega filtré | angle | correction',flush=True)
            while True:
                now=time.monotonic();elapsed=now-started;delta=now-previous;previous=now
                if link.failure:raise RuntimeError(link.failure)
                target_speed=a.vitesse
                if a.distance is not None:
                    remaining=a.distance-pose[0]
                    if remaining<-.02:raise RuntimeError('Dépassement distance supérieur à 2 cm')
                    if abs(pose[1])>.05 or abs(pose[2])>.25:raise RuntimeError('Déviation trop grande : arrêt de cet essai')
                    target_speed=min(target_speed,max(0,1.2*remaining),np.sqrt(.1*max(0,remaining)))
                    if remaining<.003:target_speed=0.
                speed=float(np.clip(target_speed,speed-.12*delta,speed+.12*delta))
                samples=link.take()
                for stamp,velocity,wh,dt in samples:
                    last_encoder=stamp;wheels=np.asarray(wh);measured=velocity;pose=integrate(pose,velocity,dt)
                    if not a.sans_synchro:command=control.command(speed,wheels,pose[2],dt,braking=target_speed<a.vitesse-.01)
                    else:command=np.array([speed,0.])
                    targets=np.array([command[0]+.2*command[1],command[0]-.2*command[1]])
                    row=[stamp-started,dt,*wheels,*velocity,control.filtered,pose[2],pose[0],pose[1],*command,*targets,control.integral];rows.append(row);writer.writerow(row);file.flush()
                    stable=stable+1 if a.distance is not None and abs(a.distance-pose[0])<.005 and abs(measured[0])<.01 else 0
                    wrong=wrong+1 if speed>.03 and measured[0]<-.015 else 0
                if wrong>=3:raise RuntimeError('Translation mesurée dans le sens opposé')
                if now-last_encoder>.5:raise RuntimeError('Encodeurs absents')
                if a.distance is None and elapsed>=a.duree:reason='FIN_DUREE';break
                if a.distance is not None and stable>=3:reason='DISTANCE_ENCODEURS_ATTEINTE';break
                if elapsed>30:reason='TIMEOUT';break
                command[0]=speed
                # Borner le différentiel pendant le freinage : deux roues toujours en avance.
                command[1]=float(np.clip(command[1],-min(.12,1.6*speed/.4),min(.12,1.6*speed/.4)))
                link.set_command(command)
                if now-last_print>.4:
                    print(f'{speed:.3f} | {wheels[0]:.3f} | {wheels[1]:.3f} | {measured[1]:+.4f} | {control.filtered:+.4f} | {np.rad2deg(pose[2]):+.2f}° | {command[1]:+.4f}',flush=True);last_print=now
                deadline+=.05;time.sleep(max(0,deadline-time.monotonic()))
            link.set_command([0,0]);until=time.monotonic()+.8
            while time.monotonic()<until:
                link.set_command([0,0])
                for stamp,velocity,wh,dt in link.take():
                    pose=integrate(pose,velocity,dt)
                    row=[stamp-started,dt,*wh,*velocity,0.,pose[2],pose[0],pose[1],0.,0.,0.,0.,0.]
                    rows.append(row);writer.writerow(row);file.flush()
                time.sleep(.03)
        except KeyboardInterrupt:reason='CTRL_C'
        except Exception as exc:reason=str(exc);print('Arrêt :',reason,flush=True)
        finally:
            if link:link.set_command([0,0]);link.close()
            result=dict(raison=reason,pose_finale_encodeurs=pose.tolist(),angle_final_deg=float(np.rad2deg(pose[2])),gains_individuels_arduino_modifies=False)
            if rows:
                data=np.array(rows);mask=(data[:,0]>=1.2)&(data[:,0]<=min(a.duree-.15,data[-1,0])) if a.distance is None else (data[:,0]>=1.2)&(data[:,10]>=.8*a.vitesse)
                if mask.any():
                    stable_data=data[mask];mean_w=float(np.sum(stable_data[:,5]*stable_data[:,1])/np.sum(stable_data[:,1]))
                    rms_w=float(np.sqrt(np.mean(stable_data[:,5]**2)));means=stable_data[:,2:4].mean(axis=0)
                    criteria=dict(omega_moyen_max_rad_s=.005,omega_rms_max_rad_s=.02,ecart_vitesse_moyenne_max_m_s=.01,angle_final_max_deg=.75)
                    acceptable=bool(abs(mean_w)<.005 and rms_w<.02 and np.max(abs(means-a.vitesse))<.01 and abs(np.rad2deg(pose[2]))<.75)
                    result.update(nombre_mesures_regime=int(mask.sum()),omega_moyen_regime_rad_s=mean_w,omega_rms_regime_rad_s=rms_w,vitesses_moyennes_G_D=means.tolist(),mismatch_moyen_roues_m_s=float(np.mean(stable_data[:,2]-stable_data[:,3])),criteres=criteria,objectif_regime=acceptable)
            (folder/'resultat.json').write_text(json.dumps(result,indent=2));print('Moteurs arrêtés. Résultat :',json.dumps(result),flush=True)
if __name__=='__main__':main()
