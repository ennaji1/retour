# Repère actuel — diagnostic image/encodeurs

Broches gauche DIR7/PWM6/A21/B20, droite DIR2/PWM3/A19/B18.
MOTOR_G=+1, MOTOR_D=−1 ; ENCODER_G=−1, ENCODER_D=+1.
Python omega-sign=+1.
Par rapport au firmware du dernier essai 150152 : roues logiques permutées, translation conservée et rotation inversée. Même transformation en commande et mesures.
Voir diagnostic_rotation_image.json : 82 paires de rotations quasi seules, sens image incompatible avec signe encodeurs dans toutes les paires.
Le résultat du prochain essai physique reste à observer.
