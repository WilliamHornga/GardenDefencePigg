import random
from pathlib import Path
import cv2
from ultralytics import YOLO

'''This code tests the YOLO model on single images or a dataset to validate the prediction performance'''

def predict_single_image(model, image, conf=0.1):
    '''Predict on a single image using the YOLO model.'''
    if isinstance(model, (str, Path)):
        model = YOLO(str(model))

    results = model(image, conf=conf, verbose=False)
    return results


def test_random_validation_images(model_path, val_images_dir, num_images=10):
    # Load weights
    print(f"Laddar modell från {model_path}...")
    model = YOLO(model_path)

    # Locate the validation images directory
    val_path = Path(val_images_dir)
    image_extensions = ['*.jpg', '*.jpeg', '*.png', '*.JPG']
    all_images = []
    for ext in image_extensions:
        all_images.extend(list(val_path.glob(ext)))

    if not all_images:
        print(f"Hittade inga bilder i {val_path}! Kontrollera sökvägen.")
        return

    # Sample 10 images
    sample_count = min(num_images, len(all_images))
    selected_images = random.sample(all_images, sample_count)
    print(f"Visar {sample_count} slumpmässiga bilder. Stäng fönstret med valfri tangent för nästa bild.")

    # Loop over selected images and run predictions
    for i, img_path in enumerate(selected_images, 1):
        print(f"[{i}/{sample_count}] Analyserar: {img_path.name}")

        results = predict_single_image(model, str(img_path), conf=0.1)
        print('results:', results)

        annotated_frame = results[0].plot()

        # Display result
        window_title = f"Bambi Turret Test - {img_path.name}"
        cv2.imshow(window_title, annotated_frame)

        key = cv2.waitKey(0) & 0xFF
        if key == ord('q'):
            print("Avbryter testet...")
            break

    cv2.destroyAllWindows()
    print("Alla testbilder genomgångna!")

if __name__ == '__main__':
    # paths to the model weights and validation images
    MODEL_WEIGHTS = "runs/detect/Turret_AI/run_1-5/weights/best.pt"
    VAL_IMAGES = "datasets/images/val"

