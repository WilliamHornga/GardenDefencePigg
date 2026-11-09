import random
from pathlib import Path
import cv2
from ultralytics import YOLO


def predict_single_image(model, image, conf=0.1):
    """Run YOLO inference on one image and return the raw prediction results.

    Args:
        model: A loaded YOLO model instance, or a path to the weights file.
        image: A single image as a numpy array, a file path, or a Path object.
        conf: Confidence threshold for detections.

    Returns:
        List of YOLO Results objects from a single image.
    """
    if isinstance(model, (str, Path)):
        model = YOLO(str(model))

    results = model(image, conf=conf, verbose=False)
    return results


def test_random_validation_images(model_path, val_images_dir, num_images=10):
    # 1. Ladda din tränade modell
    print(f"Laddar modell från {model_path}...")
    model = YOLO(model_path)

    # 2. Hitta alla bilder i valideringsmappen
    val_path = Path(val_images_dir)
    image_extensions = ['*.jpg', '*.jpeg', '*.png', '*.JPG']
    all_images = []
    for ext in image_extensions:
        all_images.extend(list(val_path.glob(ext)))

    if not all_images:
        print(f"Hittade inga bilder i {val_path}! Kontrollera sökvägen.")
        return

    # 3. Slumpa ut max 10 bilder (eller färre om det finns totalt färre än 10)
    sample_count = min(num_images, len(all_images))
    selected_images = random.sample(all_images, sample_count)
    print(f"Visar {sample_count} slumpmässiga bilder. Stäng fönstret med valfri tangent för nästa bild.")

    # 4. Loopa igenom bilderna och kör prediktion
    for i, img_path in enumerate(selected_images, 1):
        print(f"[{i}/{sample_count}] Analyserar: {img_path.name}")

        results = predict_single_image(model, str(img_path), conf=0.1)
        print('results:', results)

        # Hitta den ritade bilden med rutor från ultralytics
        annotated_frame = results[0].plot()

        # Visa bilden i ett fönster via OpenCV
        window_title = f"Bambi Turret Test - {img_path.name}"
        cv2.imshow(window_title, annotated_frame)

        key = cv2.waitKey(0) & 0xFF
        if key == ord('q'):
            print("Avbryter testet...")
            break

    cv2.destroyAllWindows()
    print("Alla testbilder genomgångna!")

if __name__ == '__main__':
    # Sökvägar baserat på din tidigare struktur
    MODEL_WEIGHTS = "runs/detect/Turret_AI/run_1-5/weights/best.pt"
    VAL_IMAGES = "datasets/images/val"

    #test_random_validation_images(MODEL_WEIGHTS, VAL_IMAGES, num_images=10)